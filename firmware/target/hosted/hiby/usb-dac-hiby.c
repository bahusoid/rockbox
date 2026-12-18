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

/* Host PCM for the HiBy USB DAC gadget mode.
 *
 * The vendor kernel's UAC2 gadget function "uac_sa" (a fork of f_uac2)
 * exposes the char device /dev/uac_sa. Whatever the function's c_srate,
 * c_ssize and c_chmask, it offers the host fixed alternatives: 32, 44.1,
 * 48, 88.2, 96, 176.4, 192, 352.8 and 384 kHz, 16-, 24- or 32-bit PCM, and
 * native DSD (alt 4). The host picks one when it starts a stream. The
 * driver converts the PCM to left-justified S32 stereo, into a kernel ring
 * of ~170 ms (sized for the rate), and its asynchronous feedback endpoint
 * asks the host for more or less to keep that ring half full. So whoever
 * reads it sets the pace, and the ring is the jitter buffer: no ring of our
 * own is needed, and nothing has to be resampled as long as the output
 * plays at the host's rate.
 *
 * The driver's file operations (no poll(), all non-blocking):
 *  - read() returns the count asked for (at most half the ring) once that
 *    much is there, else 0. It returns -1 before the first stream, and once
 *    after the host changed the rate or the format (that is: started a
 *    stream).
 *  - ioctl 0 tells whether the ring is at least half full, ioctl 1 gives
 *    the format, the rate the host set (44.1 kHz until it sets one) and the
 *    bits (always 32), and acknowledges a change like read() does.
 *
 * The mixer's get_more callback reads it directly: wait for the ring to be
 * half full, then take a chunk per call. On a new rate it plays silence and
 * leaves the kernel ring to fill while a Rockbox thread switches the
 * output to that rate.
 */

#include <errno.h>
#include <fcntl.h>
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
#define UAC_SA_HALF_FULL  0     /* ioctl: int, 1 once the ring is half full */
#define UAC_SA_GET_STATUS 1     /* ioctl: int[3] = { format, rate_hz, bits } */
#define UAC_SA_FMT_PCM    1
#define UAC_SA_FMT_DSD    2     /* native DSD: we can't play it */
#define UAC_SA_FRAME_SIZE 8     /* S32 stereo */

#define DAC_CHAN          PCM_MIXER_CHAN_USBAUDIO
/* One mixer frame. Read at once: at most half the smallest kernel ring
 * (64 KB, at 48 kHz and below). */
#define DAC_CHUNK_FRAMES  MIX_FRAME_SAMPLES

static int dac_fd = -1;
static volatile bool dac_running;
static volatile bool dac_pcm = true;        /* the host sends PCM, not DSD */
static volatile unsigned int dac_rate;      /* the host's, as last seen */
static volatile unsigned int dac_play_rate; /* the output's */
static volatile long dac_sound_tick;        /* last time the host sent sound */
static bool dac_buffering;                  /* callback's */

/* Callback context, or the Rockbox thread while the channel is stopped:
 * what is the host sending now? Also acknowledges a change. */
static void dac_read_status(void)
{
    int st[3] = { 0, 0, 0 };

    if (ioctl(dac_fd, UAC_SA_GET_STATUS, st) < 0)
        return;
    dac_pcm = st[0] != UAC_SA_FMT_DSD;
    if (st[1] >= SAMPR_8 && st[1] <= SAMPR_384)
        dac_rate = st[1];
}

static bool dac_half_full(void)
{
    int half = 0;
    return ioctl(dac_fd, UAC_SA_HALF_FULL, &half) == 0 && half;
}

/* Mixer callback (PCM callback context: never blocks). Silence while the
 * kernel ring fills up, else the next chunk of it. Double buffered so the
 * returned pointer stays valid until the following call. */
static void dac_get_more(const void **start, size_t *size)
{
    static int32_t in[DAC_CHUNK_FRAMES * 2];
    static int16_t out[2][DAC_CHUNK_FRAMES * 2];
    static int which;
    int16_t *buf = out[which ^= 1];
    int frames = 0;

    *start = buf;
    *size = sizeof(out[0]);

    if (dac_buffering)
    {
        /* Nothing is read meanwhile, so look for a change here. A new rate
         * waits for the output to switch, its data kept in the kernel. */
        dac_read_status();
        if (dac_rate != dac_play_rate || !dac_half_full())
            goto pad;
        dac_buffering = false;
    }

    ssize_t n = read(dac_fd, in, sizeof(in));
    if (n <= 0)
    {
        /* -1: a new stream, rate or format, or no stream yet.
         *  0: an underrun, or the host stopped streaming. */
        if (n < 0)
            dac_read_status();
        dac_buffering = true;
        goto pad;
    }
    if (!dac_pcm)
        goto pad;           /* DSD bits as PCM would be loud noise */

    frames = n / UAC_SA_FRAME_SIZE;
    int16_t sound = 0;
    for (int i = 0; i < 2 * frames; i++)
    {
        buf[i] = in[i] >> 16;
        sound |= buf[i];
    }
    if (sound)
        dac_sound_tick = current_tick;

pad:
    memset(&buf[2 * frames], 0, (DAC_CHUNK_FRAMES - frames) * 2 * sizeof(int16_t));
}

/* Rockbox thread: (re)start the channel at the host's rate */
static void play_at(unsigned int rate)
{
    static const struct mixer_play_cbs cbs = { .get_more = dac_get_more };

    /* Takes the PCM lock: the callback isn't running once it returns */
    mixer_channel_stop(DAC_CHAN);

    logf("usb dac: %u Hz", rate);
    dac_play_rate = rate;
    mixer_set_frequency(rate);

    dac_buffering = true;
    mixer_channel_set_amplitude(DAC_CHAN, MIX_AMP_UNITY);
    mixer_channel_play_data(DAC_CHAN, &cbs, NULL, 0);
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
 * block on the file either.)
 *
 * While the DAC plays, a tick task wakes the thread when the host's rate
 * changes, so it switches the output promptly. */

#define UDC_STATE   "/sys/class/udc/13500000.otg_new/state"

enum { DAC_EV_CHECK = 1 };

static long dac_stack[DEFAULT_STACK_SIZE / sizeof(long)];
static struct event_queue dac_queue;
static struct mutex dac_mtx;
static unsigned int dac_monitor_id;
static bool dac_attached;
static bool dac_blocked;

static volatile bool dac_switch_posted;

/* Tick: the callback saw a new rate. Post once, the thread switches. */
static void dac_tick(void)
{
    if (dac_rate != dac_play_rate && !dac_switch_posted)
    {
        dac_switch_posted = true;
        queue_post(&dac_queue, DAC_EV_CHECK, 0);
    }
}

/* Start taking the host's PCM. The node exists: attach waited for it. */
static bool pump_start(void)
{
    /* Close-on-exec: a helper spawned meanwhile mustn't keep it open (the
     * driver allows one opener) */
    dac_fd = open(UAC_SA_DEV, O_RDONLY | O_CLOEXEC);
    if (dac_fd < 0)
    {
        logf("uac_sa open failed (%d)", errno);
        return false;
    }

    /* The rate of the host's stream, if it already set one */
    dac_rate = SAMPR_44;
    dac_pcm = true;
    dac_read_status();

    dac_sound_tick = current_tick - HZ;
    dac_switch_posted = false;
    dac_running = true;
    play_at(dac_rate);
    tick_add_task(dac_tick);
    return true;
}

static void pump_stop(void)
{
    if (!dac_running)
        return;

    tick_remove_task(dac_tick);
    mixer_channel_stop(DAC_CHAN);
    dac_running = false;

    close(dac_fd);
    dac_fd = -1;
}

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
    dac_switch_posted = false;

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
    else if (dac_running && dac_rate != dac_play_rate)
    {
        /* The host started a stream at another rate */
        play_at(dac_rate);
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

/* The output's rate, the host's stream's (or the driver's default until
 * the host starts one) */
unsigned int usb_dac_get_rate(void)
{
    return dac_running ? dac_play_rate : 0;
}

/* A paused host player may keep the stream running, with silence */
bool usb_dac_has_sound(void)
{
    return dac_running && TIME_BEFORE(current_tick, dac_sound_tick + HZ);
}
