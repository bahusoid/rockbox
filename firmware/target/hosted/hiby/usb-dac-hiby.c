/***************************************************************************
 *             __________               __   ___.
 *   Open      \______   \ ____   ____ |  | _\_ |__   _______  ___
 *   Source     |       _//  _ \_/ ___\|  |/ /| __ \ /  _ \  \/  /
 *   Jukebox    |    |   (  <_> )  \___|    < | \_\ (  <_> > <  <
 *   Firmware   |____|_  /\____/ \___  >__|_ \|___  /\____/__/\_ \
 *                     \/            \/     \/    \/            \/
 *
 * Copyright (C) 2026 by Michael McAllister
 *
 * This program is free software; you can redistribute it and/or
 * modify it under the terms of the GNU General Public License
 * as published by the Free Software Foundation; either version 2
 * of the License, or (at your option) any later version.
 *
 * This software is distributed on an "AS IS" basis, WITHOUT WARRANTY OF ANY
 * KIND, either express or implied.
 *
 ****************************************************************************/

/* Host-PCM pump for the HiBy USB DAC gadget mode.
 *
 * The vendor kernel's UAC gadget function "uac_sa" exposes the char device
 * /dev/uac_sa, which delivers the host's PCM: the isochronous OUT frames are
 * converted to left-justified S16-in-S32 stereo and queued in a kernel ring,
 * drained with read(). read() is non-blocking and returns -1 until at least
 * the requested count (which must be <= the kernel ring/2) is buffered.
 *
 * A pump thread drains it into a small single-producer/single-consumer
 * ring, the mixer's get_more callback hands that PCM to the CS43131 through
 * the normal ALSA output path, the same way firmware/usbstack/usb_audio.c
 * drives its host-PCM playback.
 */

#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include "config.h"
#include "audio.h"
#include "kernel.h"
#include "pcm_mixer.h"
#include "pcm_sampr.h"
#include "power.h"
#include "sysfs.h"
#include "system.h"
#include "thread.h"
#include "usb.h"
#include "usb-dac-hiby.h"

/*#define LOGF_ENABLE*/
#include "logf.h"

#define UAC_SA_DEV        "/dev/uac_sa"
/* ioctl: fills int[3] = { fmt, rate_hz, bits } */
#define UAC_SA_GET_STATUS 1
/* uac_sa delivers S32 stereo: 8 bytes per frame */
#define UAC_SA_FRAME_SIZE 8

/* Ring of S16 stereo frames. A power of two so head/tail wrap cleanly. */
#define DAC_RING_FRAMES   8192  /* ~186 ms at 44.1 kHz */
#define DAC_CHUNK_FRAMES  512   /* mixer buffer granularity */
/* one read()'s worth. Must stay <= the kernel ring/2 */
#define DAC_READ_BYTES    (DAC_CHUNK_FRAMES * UAC_SA_FRAME_SIZE)

static int16_t dac_ring[DAC_RING_FRAMES * 2];
static volatile unsigned int dac_head;  /* frames produced; pump only */
static volatile unsigned int dac_tail;  /* frames consumed; mixer only */
static pthread_t dac_thread;
static volatile bool dac_running;
static volatile long dac_sound_tick;    /* last time the host sent sound */
static int dac_fd = -1;

/* Mixer callback (PCM feed context). Returns the next chunk from the ring,
 * zero-padded with silence on underrun so the stream never stalls. Double
 * buffered so the returned pointer stays valid until the following call. */
static void dac_get_more(const void **start, size_t *size)
{
    static int16_t out[2][DAC_CHUNK_FRAMES * 2];
    static int which;
    int16_t *buf;

    which ^= 1;
    buf = out[which];

    unsigned int tail = dac_tail;
    unsigned int avail = dac_head - tail;         /* wrap-safe */
    avail = MIN(avail, DAC_CHUNK_FRAMES);

    for (unsigned int i = 0; i < avail; i++)
    {
        unsigned int idx = (tail + i) & (DAC_RING_FRAMES - 1);
        buf[2 * i]     = dac_ring[2 * idx];
        buf[2 * i + 1] = dac_ring[2 * idx + 1];
    }
    memset(&buf[2 * avail], 0,
           (DAC_CHUNK_FRAMES - avail) * 2 * sizeof(int16_t));
    dac_tail = tail + avail;

    *start = buf;
    *size = DAC_CHUNK_FRAMES * 2 * sizeof(int16_t);
}

/* Drain /dev/uac_sa into the ring. The driver's only file
 * operations are open/read/ioctl (there is no poll()), so retry with a
 * short sleep when the host has not queued a full chunk yet.
 *
 * This is a raw pthread, not a Rockbox thread, so it must use usleep()
 * rather than the cooperative sleep() (which only the scheduler's own
 * threads may call). */
static void *dac_pump_thread(void *arg)
{
    int32_t rbuf[DAC_READ_BYTES / sizeof(int32_t)];
    (void)arg;

    while (dac_running)
    {
        unsigned int head = dac_head;

        /* Leave room for a full read; else wait for the mixer to drain */
        if (head - dac_tail > DAC_RING_FRAMES - DAC_CHUNK_FRAMES)
        {
            usleep(1000);
            continue;
        }

        ssize_t n = read(dac_fd, rbuf, DAC_READ_BYTES);
        if (n <= 0)
        {
            usleep(1000);       /* no host data queued yet */
            continue;
        }

        int frames = n / UAC_SA_FRAME_SIZE;
        int16_t sound = 0;
        for (int i = 0; i < frames; i++)
        {
            unsigned int idx = (head + i) & (DAC_RING_FRAMES - 1);
            dac_ring[2 * idx]     = (int16_t)(rbuf[2 * i]     >> 16);
            dac_ring[2 * idx + 1] = (int16_t)(rbuf[2 * i + 1] >> 16);
            sound |= dac_ring[2 * idx] | dac_ring[2 * idx + 1];
        }
        dac_head = head + frames;
        if (sound)
            dac_sound_tick = current_tick;
    }

    return NULL;
}

/* Start pumping the host's PCM into the mixer. The node exists: attach
 * waited for it. */
static bool pump_start(void)
{
    static const struct mixer_play_cbs cbs = { .get_more = dac_get_more };

    dac_fd = open(UAC_SA_DEV, O_RDWR);
    if (dac_fd < 0)
    {
        logf("uac_sa open failed (%d)", errno);
        return false;
    }

    int rate = USB_DAC_SAMPLE_RATE;
#ifdef LOGF_ENABLE
    // Both on Windows and Linux it always returns 44100 instead of requested rate (which indicates some generic issue).
    // But since we hardcoded the only supported rate with USB_DAC_SAMPLE_RATE in gadget config (see usb-hiby-gadget.c),
    // it should be safe to ignore the mismatch and just log it for debugging purposes.
    int st[3] = {0, 0, 0};
    int status_ok = ioctl(dac_fd, UAC_SA_GET_STATUS, st);
    int reported_rate = st[1];
    if (reported_rate && reported_rate != rate)
    {
        logf("uac_sa rate mismatch: ioctl %d, reported %d, expected %d",
             status_ok, reported_rate, rate);
    }
#endif
    mixer_set_frequency(rate);

    dac_head = dac_tail = 0;
    dac_sound_tick = current_tick - HZ;
    dac_running = true;
    if (pthread_create(&dac_thread, NULL, dac_pump_thread, NULL) != 0)
    {
        logf("uac_sa pump thread failed");
        dac_running = false;
        close(dac_fd);
        dac_fd = -1;
        return false;
    }

    mixer_channel_set_amplitude(PCM_MIXER_CHAN_USBAUDIO, MIX_AMP_UNITY);
    mixer_channel_play_data(PCM_MIXER_CHAN_USBAUDIO, &cbs, NULL, 0);
    return true;
}

static void pump_stop(void)
{
    if (!dac_running)
        return;

    dac_running = false;
    pthread_join(dac_thread, NULL);
    mixer_channel_stop(PCM_MIXER_CHAN_USBAUDIO);

    if (dac_fd >= 0)
    {
        close(dac_fd);
        dac_fd = -1;
    }
}

/* ---- in use only while a computer is connected ----
 *
 * The gadget offers the DAC whenever the usb-dac setting says so, cable or
 * not, but it only takes the output (stops local playback, pumps the
 * host's PCM) while a computer has the device configured. The UDC's state
 * tells. A Rockbox thread reads it twice a second while the DAC is
 * attached and USB power is in (a computer can come and go with the cable
 * in: it sleeps, reboots). Otherwise the thread sleeps until woken: by
 * attach/detach, or by usb_dac_power_changed() when USB power comes or
 * goes. The state file can't wake it: it changes with a sysfs notify, not
 * a uevent. (All Rockbox threads share one OS thread here, so nothing may
 * block on the file either.) */

#define UDC_STATE   "/sys/class/udc/13500000.otg_new/state"

enum { DAC_EV_CHECK = 1 };

static long dac_stack[DEFAULT_STACK_SIZE / sizeof(long)];
static struct event_queue dac_queue;
static struct mutex dac_mtx;
static unsigned int dac_monitor_id;
static bool dac_attached;
static bool dac_blocked;

static bool usb_powered(void)
{
    /* Cached, re-read on power supply uevents (netlink monitor) */
    return power_input_status() == POWER_INPUT_USB_CHARGER;
}

static bool host_connected(void)
{
    char state[24];

    if (!usb_powered())
        return false;
    if (!sysfs_get_string(UDC_STATE, state, sizeof(state)))
        return false;
    return !strcmp(state, "configured");
}

static void dac_check(void)
{
    mutex_lock(&dac_mtx);

    bool want = dac_attached && !dac_blocked && host_connected();
    if (want && !dac_running)
    {
        /* The output is the computer's now. This yields: look again. */
        audio_stop();
        if (dac_attached && !dac_blocked)
            pump_start();
    }
    else if (!want && dac_running)
    {
        pump_stop();
    }

    mutex_unlock(&dac_mtx);
}

static void dac_monitor_thread(void)
{
    struct queue_event ev;

    while (1)
    {
        if (dac_attached && usb_powered())
            queue_wait_w_tmo(&dac_queue, &ev, HZ / 2);
        else
            queue_wait(&dac_queue, &ev);
        dac_check();
    }
}

static void dac_init_once(void)
{
    if (dac_monitor_id)
        return;

    mutex_init(&dac_mtx);
    queue_init(&dac_queue, false);
    dac_monitor_id = create_thread(dac_monitor_thread, dac_stack,
                                   sizeof(dac_stack), 0, "usb dac"
                                   IF_PRIO(, PRIORITY_SYSTEM) IF_COP(, CPU));
}

bool usb_dac_attach(void)
{
    /* The node is created asynchronously when the UDC binds; during boot
     * the hotplug helper can lag behind, so wait briefly for it. This runs
     * on a Rockbox thread, so sleep() yields to the cooperative scheduler
     * instead of stalling every other thread the way usleep() would. */
    for (int tries = 50; access(UAC_SA_DEV, F_OK) != 0; tries--)
    {
        if (tries == 0)
        {
            logf("uac_sa never appeared");
            return false;
        }
        sleep(HZ / 50);     /* 20 ms */
    }

    dac_init_once();
    dac_attached = true;
    queue_post(&dac_queue, DAC_EV_CHECK, 0);
    return true;
}

void usb_dac_detach(void)
{
    if (!dac_monitor_id)
        return;

    mutex_lock(&dac_mtx);
    dac_attached = false;
    pump_stop();
    mutex_unlock(&dac_mtx);
}

bool usb_dac_attached(void)
{
    return dac_attached;
}

/* From usb_detect(), in the tick: wake the thread to look again */
void usb_dac_power_changed(void)
{
    if (dac_monitor_id && dac_attached)
        queue_post(&dac_queue, DAC_EV_CHECK, 0);
}

void usb_dac_set_blocked(bool blocked)
{
    dac_blocked = blocked;
    if (!dac_monitor_id)
        return;
    if (blocked)
    {
        /* Give the output back right away */
        mutex_lock(&dac_mtx);
        pump_stop();
        mutex_unlock(&dac_mtx);
    }
    else
        queue_post(&dac_queue, DAC_EV_CHECK, 0);
}

bool usb_audio_get_active(void)
{
    return dac_running;
}

/* A paused host player may keep the stream running, with silence */
bool usb_dac_has_sound(void)
{
    return dac_running && TIME_BEFORE(current_tick, dac_sound_tick + HZ);
}
