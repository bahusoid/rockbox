/***************************************************************************
 *             __________               __   ___.
 *   Open      \______   \ ____   ____ |  | _\_ |__   _______  ___
 *   Source     |       _//  _ \_/ ___\|  |/ /| __ \ /  _ \  \/  /
 *   Jukebox    |    |   (  <_> )  \___|    < | \_\ (  <_> > <  <
 *   Firmware   |____|_  /\____/ \___  >__|_ \|___  /\____/__/\_ \
 *                     \/            \/     \/    \/            \/
 *
 * Copyright (C) 2026 by Roman Artiukhin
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

/* Bluetooth receiver (A2DP sink), see bt-rx-hiby.h.
 *
 * Audio: BlueALSA, restarted with the a2dp-sink profile only, offers the
 * sender's audio as an ALSA capture PCM. A pump pthread reads it at its
 * own rate (no resampling: the output is switched to that rate) into a
 * ring that a mixer channel of its own plays. The pump sleeps in poll()
 * while the sender sends nothing; the channel stops itself after a couple
 * of seconds of that, which lets the PCM output stop too.
 *
 * What the sender plays: BlueZ's AVRCP controller exposes the sender's
 * player as org.bluez.MediaPlayer1. A "dbus-monitor" child prints its
 * property changes, so nothing is polled. Keys go out with dbus-send.
 *
 * Threads: everything named bt_rx_mgr_* runs on the Bluetooth manager
 * pthread (bt-hiby.c), the pump on its own pthread, rx_get_more() in the
 * PCM callback, hiby_bt_rx_* (but the mgr ones) on Rockbox threads. The
 * pthreads never call into the Rockbox kernel; reading current_tick is
 * fine. */

#include "config.h"

#include <alsa/asoundlib.h>
#include <ctype.h>
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <pthread.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <time.h>
#include <unistd.h>

#include "kernel.h"     /* current_tick, HZ */
#include "system.h"
#include "pcm.h"
#include "pcm_mixer.h"
#include "pcm-internal.h"   /* pcm_is_playing() */
#include "string-extra.h"   /* strlcpy() */
#include "bt-hiby.h"
#include "bt-rx-hiby.h"

#define RX_CHAN             PCM_MIXER_CHAN_BTRX

/* Ring of S16 stereo frames, a power of two so head/tail wrap cleanly.
 * Way more than is ever kept: the channel may take a little while to be
 * (re)started once audio arrives. */
#define RX_RING_FRAMES      32768
#define RX_CHUNK_FRAMES     512         /* mixer buffer granularity */
/* Capture buffer; the pump wakes once a fifth of it is there */
#define RX_CAPTURE_US       100000
/* Kept in the ring: enough to ride out the pump's and the sender's
 * jitter. The sender's clock isn't ours: above HIGH a frame a chunk is
 * dropped, below LOW one repeated, which isn't heard. */
#define RX_TARGET_MS        80
#define RX_LOW_MS           40
#define RX_HIGH_MS          140
#define RX_JUMP_MS          300         /* way off (a restart): jump */
/* Nothing for this long: stop the channel (the sender paused) */
#define RX_IDLE_MS          2000

#define RX_DEFAULT_BLUEALSA "/usr/bin/bluealsa -p a2dp-source --a2dp-volume"
#define RX_APTX_SHIM        "/tmp/rockbox-bt-rx-aptx.so"
#define RX_EXEC_TIMEOUT_MS  3000

/* ---- shared state ---- */

static pthread_mutex_t rx_mtx = PTHREAD_MUTEX_INITIALIZER;
static struct hiby_bt_rx_info rx;               /* rx_mtx */
static volatile unsigned int rx_gen;            /* bumped under rx_mtx */
static char player_path[128];                   /* rx_mtx */
/* The sender's addressed player (MediaControl1.Player): a sender can have
 * stale ones besides. Its properties are fetched again when it changes. */
static char active_player[128];                 /* rx_mtx */
static bool player_refresh;                     /* rx_mtx */
/* Whose transport rx.volume is: it's reported before the PCM shows up */
static char volume_mac[HIBY_BT_MAC_LEN];        /* rx_mtx */

#define RX_CTL_QUEUE 8
static enum hiby_bt_rx_ctl ctl_queue[RX_CTL_QUEUE]; /* rx_mtx */
static int ctl_count;                           /* rx_mtx */

/* ---- audio: pump -> ring -> mixer ---- */

static int16_t rx_ring[RX_RING_FRAMES * 2];
static volatile unsigned int rx_head;   /* frames produced; pump only */
static volatile unsigned int rx_tail;   /* frames consumed; consumer only */
static volatile unsigned int rx_rate;   /* of what's in the ring, 0 none */
static volatile unsigned int rx_flush;  /* bumped by the pump on a reopen */
static volatile long rx_data_tick;      /* last audio arrived */
static volatile bool rx_audio_up;       /* the current pump has a PCM open */
static volatile bool rx_details_stale;  /* pump -> manager: codec changed */

/* consumer state: rx_get_more(), or the UI while the channel is stopped */
static unsigned int c_flush;
static bool c_buffering;
static unsigned int c_idle;

struct rx_pump
{
    pthread_t thread;
    int quit[2];
    volatile bool quitting;
    volatile bool done;
    char mac[HIBY_BT_MAC_LEN];
};
static struct rx_pump *volatile pump_cur;       /* written by the manager */

/* ---- manager thread private ---- */

static bool mgr_active = false;
static char restore_cmd[256];

static pid_t dm_pid = -1;
static int dm_fd = -1;
static char dm_buf[2048];
static size_t dm_len = 0;
static long long dm_started_at = 0;
static long long dm_restart_at = 0;
static int dm_backoff_ms = 1000;

#define RX_TRUST_MAX 8
static char trust_queue[4][HIBY_BT_MAC_LEN];
static int trust_count;
static char trusted[RX_TRUST_MAX][HIBY_BT_MAC_LEN];
static int trusted_count;

struct dbus_parse
{
    bool snapshot;          /* GetManagedObjects, not a signal */
    bool removed;           /* InterfacesRemoved */
    char path[128];
    char iface[48];
    char key[32];
};
static struct dbus_parse dm_parse;

static long long now_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (long long)ts.tv_sec * 1000 + ts.tv_nsec / 1000000;
}

static inline unsigned int ms_frames(unsigned int rate, unsigned int ms)
{
    return rate * ms / 1000;
}

static void bump_locked(void)
{
    rx_gen++;
}

/* ======================================================================
 * Mixer side
 * ====================================================================== */

/* PCM callback context: never blocks, never locks */
static void rx_get_more(const void **start, size_t *size)
{
    static int16_t out[2][RX_CHUNK_FRAMES * 2];
    static int which;
    int16_t *buf = out[which ^= 1];
    unsigned int rate = rx_rate;
    unsigned int head = rx_head;
    unsigned int tail = rx_tail;
    unsigned int avail, take, frames = RX_CHUNK_FRAMES;

    __sync_synchronize(); /* ring data written before rx_head */

    if (c_flush != rx_flush)
    {
        c_flush = rx_flush;
        tail = head;
        c_buffering = true;
    }

    avail = head - tail;
    if (avail > RX_RING_FRAMES || !rate)
    {
        tail = head;
        avail = 0;
    }

    if (c_buffering ? avail >= ms_frames(rate, RX_TARGET_MS) : avail >= frames)
        c_buffering = false;
    else
        c_buffering = true;

    if (c_buffering)
    {
        c_idle += frames;
        if (!rate || c_idle >= ms_frames(rate, RX_IDLE_MS))
        {
            /* the sender went quiet: stop, the PCM can sleep. Whatever
             * scrap is left belongs to before. */
            rx_tail = head;
            *start = NULL;
            *size = 0;
            return;
        }
        memset(buf, 0, sizeof(out[0]));
        rx_tail = tail;
        *start = buf;
        *size = sizeof(out[0]);
        return;
    }
    c_idle = 0;

    take = frames;
    if (avail > ms_frames(rate, RX_JUMP_MS))
        tail = head - ms_frames(rate, RX_TARGET_MS);
    else if (avail > ms_frames(rate, RX_HIGH_MS))
        tail++;                 /* drop a frame */
    else if (avail < ms_frames(rate, RX_LOW_MS))
        take = frames - 1;      /* repeat one */

    for (unsigned int i = 0; i < take; i++)
    {
        unsigned int idx = (tail + i) & (RX_RING_FRAMES - 1);
        buf[2 * i]     = rx_ring[2 * idx];
        buf[2 * i + 1] = rx_ring[2 * idx + 1];
    }
    if (take < frames)
    {
        buf[2 * take]     = buf[2 * take - 2];
        buf[2 * take + 1] = buf[2 * take - 1];
    }

    rx_tail = tail + take;
    *start = buf;
    *size = sizeof(out[0]);
}

static const struct mixer_play_cbs rx_cbs = { .get_more = rx_get_more };

void hiby_bt_rx_audio_service(void)
{
    enum channel_status status = mixer_channel_status(RX_CHAN);
    unsigned int rate = rx_rate;
    unsigned int avail;

    if (!rx_audio_up || !rate)
    {
        if (status != CHANNEL_STOPPED)
            mixer_channel_stop(RX_CHAN);
        return;
    }

    if (status != CHANNEL_STOPPED)
    {
        /* playing at the right rate, or stalled (the PCM was stopped) */
        if (mixer_get_frequency() == rate && pcm_is_playing())
            return;
        mixer_channel_stop(RX_CHAN);
    }

    avail = rx_head - rx_tail;
    if (avail > RX_RING_FRAMES)
        avail = 0;
    if (avail < ms_frames(rate, RX_TARGET_MS))
        return;

    if (mixer_get_frequency() != rate)
        mixer_set_frequency(rate);

    /* The channel is stopped: the consumer state is ours. Start fresh. */
    c_flush = rx_flush;
    rx_tail = rx_head - MIN(avail, ms_frames(rate, RX_TARGET_MS));
    c_buffering = false;
    c_idle = 0;

    mixer_channel_set_amplitude(RX_CHAN, MIX_AMP_UNITY);
    mixer_channel_play_data(RX_CHAN, &rx_cbs, NULL, 0);
}

void hiby_bt_rx_audio_stop(void)
{
    if (mixer_channel_status(RX_CHAN) != CHANNEL_STOPPED)
        mixer_channel_stop(RX_CHAN);
}

/* ======================================================================
 * Pump thread
 * ====================================================================== */

/* Sleep up to ms, or until told to quit. True to quit. */
static bool pump_wait(struct rx_pump *p, int ms)
{
    struct pollfd pfd = { .fd = p->quit[0], .events = POLLIN };

    if (p->quitting)
        return true;
    poll(&pfd, 1, ms);
    return p->quitting;
}

static void ring_put(const int16_t *buf, unsigned int n)
{
    unsigned int head = rx_head;
    unsigned int used = head - rx_tail;

    if (used > RX_RING_FRAMES)
        used = RX_RING_FRAMES;
    /* No one takes it (yet): drop the new, the channel catches up */
    if (n > RX_RING_FRAMES - used)
        return;

    for (unsigned int i = 0; i < n; i++)
    {
        unsigned int idx = (head + i) & (RX_RING_FRAMES - 1);
        rx_ring[2 * idx]     = buf[2 * i];
        rx_ring[2 * idx + 1] = buf[2 * i + 1];
    }

    __sync_synchronize();
    rx_head = head + n;
}

static bool find_value(char *text, const char *key, char *dst, size_t len);
static void mac_underscore(const char *mac, char *out);

/* What the sender sends, as BlueALSA decodes it. Its ALSA plugin doesn't
 * tell before hw_params (any rate is offered, then refused). */
static bool pump_stream_format(const char *mac, unsigned int *rate, bool *native)
{
    char cmd[128], out[1024], copy[sizeof(out)], val[32] = "";
    char mac_u[HIBY_BT_MAC_LEN];
    unsigned int channels = 0;

    mac_underscore(mac, mac_u);
    snprintf(cmd, sizeof(cmd),
             "exec bluealsa-cli info '/org/bluealsa/hci0/dev_%s/a2dpsnk/source'", mac_u);
    if (hiby_bt_exec(cmd, out, sizeof(out), 3000) != 0)
        return false;

    memcpy(copy, out, sizeof(out));
    if (!find_value(copy, "Sampling:", val, sizeof(val)))
        return false;
    *rate = strtoul(val, NULL, 10);

    memcpy(copy, out, sizeof(out));
    if (find_value(copy, "Channels:", val, sizeof(val)))
        channels = strtoul(val, NULL, 10);

    val[0] = '\0';
    memcpy(copy, out, sizeof(out));
    find_value(copy, "Format:", val, sizeof(val));

    *native = channels == 2 && !strcmp(val, "S16_LE");
    return *rate >= 8000;
}

static snd_pcm_t *pump_open(struct rx_pump *p, unsigned int *rate_out)
{
    char dev[96];
    snd_pcm_t *h = NULL;
    unsigned int rate = 0;
    bool native = false;

    if (!pump_stream_format(p->mac, &rate, &native))
        return NULL;

    /* Native: straight from BlueALSA. Else (aptX HD, LDAC, mono SBC...)
     * plug converts the format, never the rate. */
    snprintf(dev, sizeof(dev), native ? "bluealsa:DEV=%s,PROFILE=a2dp" :
                                        "plug:'bluealsa:DEV=%s,PROFILE=a2dp'", p->mac);
    if (snd_pcm_open(&h, dev, SND_PCM_STREAM_CAPTURE, SND_PCM_NONBLOCK) < 0)
        return NULL;

    if (snd_pcm_set_params(h, SND_PCM_FORMAT_S16_LE, SND_PCM_ACCESS_RW_INTERLEAVED,
                           2, rate, 0, RX_CAPTURE_US) < 0)
    {
        snd_pcm_close(h);
        return NULL;
    }

    snd_pcm_start(h);
    *rate_out = rate;
    return h;
}

/* Read until the PCM fails or we're told to quit. True to quit. */
static bool pump_run(struct rx_pump *p, snd_pcm_t *h)
{
    static int16_t buf[RX_CHUNK_FRAMES * 2];
    struct pollfd pfd[8];
    int n = snd_pcm_poll_descriptors_count(h);
    int empty = 0;

    if (n <= 0 || n > 7)
        return false;

    for (;;)
    {
        unsigned short revents = 0;

        pfd[0].fd = p->quit[0];
        pfd[0].events = POLLIN;
        pfd[0].revents = 0;
        if (snd_pcm_poll_descriptors(h, pfd + 1, n) != n)
            return false;

        if (poll(pfd, n + 1, -1) < 0)
        {
            if (errno == EINTR)
                continue;
            return false;
        }

        if (p->quitting || pfd[0].revents)
            return true;

        if (snd_pcm_poll_descriptors_revents(h, pfd + 1, n, &revents) < 0)
            return false;

        if (revents & (POLLERR | POLLHUP | POLLNVAL))
        {
            snd_pcm_state_t st = snd_pcm_state(h);
            if (st == SND_PCM_STATE_XRUN)
            {
                if (snd_pcm_prepare(h) < 0 || snd_pcm_start(h) < 0)
                    return false;
                continue;
            }
            if (st == SND_PCM_STATE_DISCONNECTED || !(revents & POLLIN))
                return false;
        }

        if (!(revents & POLLIN))
            continue;

        for (;;)
        {
            snd_pcm_sframes_t got = snd_pcm_readi(h, buf, RX_CHUNK_FRAMES);

            if (got == -EAGAIN || got == 0)
            {
                /* Readable with nothing to read, again and again: don't
                 * spin on it */
                if (++empty > 8 && pump_wait(p, 10))
                    return true;
                break;
            }
            empty = 0;
            if (got < 0)
            {
                if (snd_pcm_recover(h, got, 1) < 0)
                    return false;
                snd_pcm_start(h);
                break;
            }
            ring_put(buf, got);
            rx_data_tick = current_tick;
        }
    }
}

static void *pump_thread(void *arg)
{
    struct rx_pump *p = arg;
    sigset_t set;
    int failures = 0;

    /* SIGIO is for the local PCM device's handler on the main thread */
    sigemptyset(&set);
    sigaddset(&set, SIGIO);
    pthread_sigmask(SIG_BLOCK, &set, NULL);

    while (!p->quitting)
    {
        unsigned int rate = 0;
        snd_pcm_t *h = pump_open(p, &rate);

        if (!h)
        {
            /* The PCM can show up a little before it can be opened */
            if (++failures > 20 || pump_wait(p, 250))
                break;
            continue;
        }

        if (p->quitting)
        {
            snd_pcm_close(h);
            break;
        }

        if (pump_cur == p)
        {
            if (rx_rate && rx_rate != rate)
                rx_details_stale = true;
            rx_rate = rate;
            rx_flush++;
            rx_audio_up = true;

            pthread_mutex_lock(&rx_mtx);
            rx.rate = rate;
            bump_locked();
            pthread_mutex_unlock(&rx_mtx);
            if (rx_details_stale)
                hiby_bt_wake();
        }

        bool quit = pump_run(p, h);

        if (pump_cur == p)
            rx_audio_up = false;
        snd_pcm_close(h);

        if (quit)
            break;
        /* A codec change or a glitch: open it again; if it's gone for
         * good, the manager stops us */
        failures = 0;
        if (pump_wait(p, 300))
            break;
    }

    if (pump_cur == p)
        rx_audio_up = false;
    p->done = true;
    return NULL;
}

static void pump_stop(void)
{
    struct rx_pump *p = pump_cur;
    char c = 'q';

    if (!p)
        return;

    pump_cur = NULL;
    rx_audio_up = false;

    p->quitting = true;
    if (write(p->quit[1], &c, 1) < 0) { /* full: it'll see quitting */ }

    for (int i = 0; i < 300 && !p->done; i++)
        usleep(10000);

    if (p->done)
    {
        pthread_join(p->thread, NULL);
        close(p->quit[0]);
        close(p->quit[1]);
        free(p);
    }
    else
    {
        /* Stuck in BlueALSA (closing on a vanished FIFO...): let it be.
         * It touches nothing shared once it gets out. */
        pthread_detach(p->thread);
    }
}

static void pump_start(const char *mac)
{
    struct rx_pump *p;

    pump_stop();

    p = calloc(1, sizeof(*p));
    if (!p)
        return;

    snprintf(p->mac, sizeof(p->mac), "%s", mac);
    if (pipe(p->quit) < 0)
    {
        free(p);
        return;
    }
    fcntl(p->quit[0], F_SETFD, FD_CLOEXEC);
    fcntl(p->quit[1], F_SETFD, FD_CLOEXEC);
    fcntl(p->quit[1], F_SETFL, fcntl(p->quit[1], F_GETFL) | O_NONBLOCK);

    rx_rate = 0;
    rx_details_stale = false;
    pump_cur = p;

    /* A small stack: the default 8 MB all counts against the device's
     * little memory (see the note on vfork() in bt-hiby.c) */
    pthread_attr_t attr;
    pthread_attr_init(&attr);
    pthread_attr_setstacksize(&attr, 256 * 1024);
    int err = pthread_create(&p->thread, &attr, pump_thread, p);
    pthread_attr_destroy(&attr);
    if (err != 0)
    {
        pump_cur = NULL;
        close(p->quit[0]);
        close(p->quit[1]);
        free(p);
    }
}

static bool pump_running(void)
{
    struct rx_pump *p = pump_cur;
    return p && !p->done;
}

/* ======================================================================
 * Helpers (manager thread)
 * ====================================================================== */

static char *trim(char *s)
{
    size_t len;

    while (*s == ' ' || *s == '\t')
        s++;

    len = strlen(s);
    while (len > 0 && isspace((unsigned char)s[len - 1]))
        s[--len] = '\0';

    return s;
}

/* Value of the first "<key> value" line of text */
static bool find_value(char *text, const char *key, char *dst, size_t len)
{
    size_t klen = strlen(key);
    char *save = NULL;

    for (char *line = strtok_r(text, "\n", &save); line;
         line = strtok_r(NULL, "\n", &save))
    {
        line = trim(line);
        if (!strncmp(line, key, klen))
        {
            snprintf(dst, len, "%s", trim(line + klen));
            return true;
        }
    }
    return false;
}

static void mac_underscore(const char *mac, char *out)
{
    for (int i = 0; i < HIBY_BT_MAC_LEN; i++)
        out[i] = mac[i] == ':' ? '_' : mac[i];
}

/* ".../dev_XX_XX_XX_XX_XX_XX[/...]" -> "XX:XX:XX:XX:XX:XX" */
static bool path_mac(const char *path, char *mac)
{
    const char *p = strstr(path, "/dev_");

    if (!p || strlen(p) < 5 + 17)
        return false;

    p += 5;
    for (int i = 0; i < 17; i++)
    {
        char c = p[i];
        if ((i % 3) == 2 ? c != '_' : !isxdigit((unsigned char)c))
            return false;
        mac[i] = c == '_' ? ':' : (char)toupper((unsigned char)c);
    }
    mac[17] = '\0';
    return true;
}

static pid_t find_pid(const char *comm)
{
    DIR *d = opendir("/proc");
    struct dirent *e;
    pid_t pid = -1;

    if (!d)
        return -1;

    while (pid < 0 && (e = readdir(d)) != NULL)
    {
        char path[64], name[32];
        int fd;
        ssize_t n;

        if (!isdigit((unsigned char)e->d_name[0]))
            continue;

        snprintf(path, sizeof(path), "/proc/%.16s/comm", e->d_name);
        fd = open(path, O_RDONLY | O_CLOEXEC);
        if (fd < 0)
            continue;
        n = read(fd, name, sizeof(name) - 1);
        close(fd);
        if (n <= 0)
            continue;
        name[n] = '\0';
        if (!strcmp(trim(name), comm))
            pid = atoi(e->d_name);
    }

    closedir(d);
    return pid;
}

static bool read_cmdline(pid_t pid, char *buf, size_t len)
{
    char path[64];
    ssize_t n;
    int fd;

    snprintf(path, sizeof(path), "/proc/%d/cmdline", (int)pid);
    fd = open(path, O_RDONLY | O_CLOEXEC);
    if (fd < 0)
        return false;
    n = read(fd, buf, len - 1);
    close(fd);
    if (n <= 0)
        return false;

    while (n > 0 && buf[n - 1] == '\0')
        n--;
    for (ssize_t i = 0; i < n; i++)
        if (buf[i] == '\0')
            buf[i] = ' ';
    buf[n] = '\0';
    return n > 0;
}

/* Not our child (the shell that started it is long gone): poll for it */
static void kill_wait(pid_t pid)
{
    if (pid <= 0)
        return;

    kill(pid, SIGTERM);
    for (int i = 0; i < 30 && kill(pid, 0) == 0; i++)
        usleep(100000);
    if (kill(pid, 0) == 0)
    {
        kill(pid, SIGKILL);
        for (int i = 0; i < 10 && kill(pid, 0) == 0; i++)
            usleep(100000);
    }
}

static bool bluealsa_up(int timeout_ms)
{
    long long deadline = now_ms() + timeout_ms;

    do
    {
        if (hiby_bt_exec("exec bluealsa-cli list-pcms", NULL, 0, 1000) == 0)
            return true;
        usleep(200000);
    } while (now_ms() < deadline);

    return false;
}

static bool bluealsa_start(const char *cmd)
{
    char sh[384];

    kill_wait(find_pid("bluealsa"));
    snprintf(sh, sizeof(sh), "%s </dev/null >/dev/null 2>&1 &", cmd);
    hiby_bt_exec(sh, NULL, 0, 2000);
    return bluealsa_up(5000);
}

/* BlueALSA's aptX fix (bt-rx-aptx-shim.c), embedded: out to a file for it
 * to preload. False if it can't be had. */
extern const unsigned char bt_rx_aptx_shim[], bt_rx_aptx_shim_end[];

static bool aptx_shim_write(void)
{
    size_t len = bt_rx_aptx_shim_end - bt_rx_aptx_shim;
    int fd = open(RX_APTX_SHIM, O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0644);
    bool ok;

    if (fd < 0)
        return false;
    ok = write(fd, bt_rx_aptx_shim, len) == (ssize_t)len;
    if (close(fd) != 0)
        ok = false;
    if (!ok)
        unlink(RX_APTX_SHIM);
    return ok;
}

static void ctl_run(const char *args, int timeout_ms)
{
    char cmd[128];

    snprintf(cmd, sizeof(cmd), "exec bluetoothctl %s", args);
    hiby_bt_exec(cmd, NULL, 0, timeout_ms);
}

static void forget_trusted(const char *mac)
{
    for (int i = 0; i < trusted_count; i++)
    {
        if (!strcasecmp(trusted[i], mac))
        {
            memmove(trusted[i], trusted[i + 1],
                    (trusted_count - i - 1) * sizeof(trusted[0]));
            trusted_count--;
            return;
        }
    }
}

static void queue_trust(const char *mac)
{
    for (int i = 0; i < trusted_count; i++)
        if (!strcasecmp(trusted[i], mac))
            return;
    for (int i = 0; i < trust_count; i++)
        if (!strcasecmp(trust_queue[i], mac))
            return;
    if (trust_count < (int)(sizeof(trust_queue) / sizeof(trust_queue[0])))
        snprintf(trust_queue[trust_count++], HIBY_BT_MAC_LEN, "%s", mac);
}

/* Sender's name and codec, after the fact */
static void fetch_details(const char *mac, bool name_too)
{
    char out[2048];
    char cmd[160];
    char mac_u[HIBY_BT_MAC_LEN];
    char name[HIBY_BT_NAME_LEN] = "";
    char codec[HIBY_BT_CODEC_LEN] = "";

    mac_underscore(mac, mac_u);
    snprintf(cmd, sizeof(cmd),
             "exec bluealsa-cli info '/org/bluealsa/hci0/dev_%s/a2dpsnk/source'", mac_u);
    if (hiby_bt_exec(cmd, out, sizeof(out), RX_EXEC_TIMEOUT_MS) == 0)
        find_value(out, "Selected codec:", codec, sizeof(codec));

    if (name_too)
    {
        snprintf(cmd, sizeof(cmd), "exec bluetoothctl info %s", mac);
        if (hiby_bt_exec(cmd, out, sizeof(out), RX_EXEC_TIMEOUT_MS) == 0)
        {
            char copy[sizeof(out)];
            memcpy(copy, out, sizeof(out));
            if (!find_value(out, "Alias:", name, sizeof(name)))
                find_value(copy, "Name:", name, sizeof(name));
        }
    }

    pthread_mutex_lock(&rx_mtx);
    if (rx.connected && !strcasecmp(rx.mac, mac))
    {
        snprintf(rx.codec, sizeof(rx.codec), "%s", codec);
        if (name[0])
            snprintf(rx.name, sizeof(rx.name), "%s", name);
        bump_locked();
    }
    pthread_mutex_unlock(&rx_mtx);
}

static void clear_player_locked(void)
{
    player_path[0] = '\0';
    rx.has_player = false;
    rx.status = HIBY_BT_RX_UNKNOWN;
    rx.title[0] = rx.artist[0] = rx.album[0] = '\0';
    rx.duration_ms = 0;
    rx.position_ms = 0;
    rx.position_tick = current_tick;
}

/* ======================================================================
 * D-Bus: what the sender plays
 * ====================================================================== */

/* "<prefix>text..."  -> text up to the last quote */
static bool unquote(const char *s, const char *prefix, char *out, size_t len)
{
    size_t plen = strlen(prefix);
    const char *end;

    if (strncmp(s, prefix, plen))
        return false;
    s += plen;
    end = strrchr(s, '"');
    if (!end)
        end = s + strlen(s);
    snprintf(out, len, "%.*s", (int)(end - s), s);
    return true;
}

static bool parse_number(const char *v, unsigned long *n)
{
    static const char *const types[] = {
        "uint32 ", "uint16 ", "int32 ", "int16 ", "uint64 ", "int64 ", "byte ",
    };

    for (size_t i = 0; i < sizeof(types) / sizeof(types[0]); i++)
    {
        size_t len = strlen(types[i]);
        if (!strncmp(v, types[i], len))
        {
            *n = strtoul(v + len, NULL, 0);
            return true;
        }
    }
    return false;
}

/* Elapsed as of now: what the UI interpolates, folded in */
static unsigned long position_now_locked(void)
{
    unsigned long pos = rx.position_ms;

    if (rx.status == HIBY_BT_RX_PLAYING)
        pos += (unsigned long)(current_tick - rx.position_tick) * (1000 / HZ);
    return pos;
}

static void player_value(const char *path, const char *mac, const char *key,
                         const char *v)
{
    char text[HIBY_BT_RX_TEXT_LEN];
    unsigned long n;

    pthread_mutex_lock(&rx_mtx);

    /* One sender at a time: its player only, and of its players the one
     * it says is in use */
    if (rx.connected && strcasecmp(rx.mac, mac))
        goto out;
    if (active_player[0] && strcmp(active_player, path))
        goto out;

    if (strcmp(player_path, path))
    {
        clear_player_locked();
        snprintf(player_path, sizeof(player_path), "%s", path);
        rx.has_player = true;
    }

    if (!strcmp(key, "Status") && unquote(v, "string \"", text, sizeof(text)))
    {
        enum hiby_bt_rx_play_status st =
            !strcmp(text, "playing") ? HIBY_BT_RX_PLAYING :
            !strcmp(text, "paused") ? HIBY_BT_RX_PAUSED :
            strstr(text, "seek") ? HIBY_BT_RX_SEEKING : HIBY_BT_RX_STOPPED;

        rx.position_ms = position_now_locked();
        rx.position_tick = current_tick;
        rx.status = st;
    }
    else if (!strcmp(key, "Position") && parse_number(v, &n))
    {
        /* 0xffffffff: not reported */
        rx.position_ms = n < 0x7fffffff ? n : 0;
        rx.position_tick = current_tick;
    }
    else if (!strcmp(key, "Track"))
    {
        /* A new track: only what it reports counts */
        rx.title[0] = rx.artist[0] = rx.album[0] = '\0';
        rx.duration_ms = 0;
        rx.position_ms = 0;
        rx.position_tick = current_tick;
    }
    else if (!strcmp(key, "Title"))
        unquote(v, "string \"", rx.title, sizeof(rx.title));
    else if (!strcmp(key, "Artist"))
        unquote(v, "string \"", rx.artist, sizeof(rx.artist));
    else if (!strcmp(key, "Album"))
        unquote(v, "string \"", rx.album, sizeof(rx.album));
    else if (!strcmp(key, "Duration") && parse_number(v, &n))
        rx.duration_ms = n < 0x7fffffff ? n : 0; /* 2^31-1: not reported */
    else
        goto out;

    bump_locked();
out:
    pthread_mutex_unlock(&rx_mtx);
}

static void parse_value(struct dbus_parse *ps, const char *v)
{
    char mac[HIBY_BT_MAC_LEN];
    unsigned long n;

    if (!ps->key[0] || !path_mac(ps->path, mac))
        return;

    if (!strcmp(ps->iface, "org.bluez.MediaPlayer1"))
    {
        player_value(ps->path, mac, ps->key, v);
    }
    else if (!strcmp(ps->iface, "org.bluez.MediaControl1"))
    {
        char path[sizeof(active_player)];

        if (!strcmp(ps->key, "Player") && unquote(v, "object path \"", path, sizeof(path)))
        {
            pthread_mutex_lock(&rx_mtx);
            if ((!rx.connected || !strcasecmp(rx.mac, mac)) &&
                strcmp(active_player, path))
            {
                strlcpy(active_player, path, sizeof(active_player));
                if (strcmp(player_path, path))
                {
                    clear_player_locked();
                    bump_locked();
                }
                player_refresh = true;
            }
            pthread_mutex_unlock(&rx_mtx);
        }
    }
    else if (!strcmp(ps->iface, "org.bluez.MediaTransport1"))
    {
        if (!strcmp(ps->key, "Volume") && parse_number(v, &n))
        {
            pthread_mutex_lock(&rx_mtx);
            if (!strcasecmp(rx.mac, mac) || !rx.connected)
            {
                rx.volume = (int)n;
                strlcpy(volume_mac, mac, sizeof(volume_mac));
                bump_locked();
            }
            pthread_mutex_unlock(&rx_mtx);
        }
    }
    else if (!strcmp(ps->iface, "org.bluez.Device1"))
    {
        /* Paired from the sender's side: trust it, or every connection
         * of it needs an agent's yes */
        if (!ps->snapshot &&
            (!strcmp(ps->key, "Connected") || !strcmp(ps->key, "Paired")) &&
            !strcmp(v, "boolean true"))
        {
            /* Paired anew (it was removed meanwhile): trust it anew */
            if (!strcmp(ps->key, "Paired"))
                forget_trusted(mac);
            queue_trust(mac);
        }
    }
}

static void parse_line(struct dbus_parse *ps, char *line)
{
    char text[128];

    line = trim(line);

    if (!strncmp(line, "signal ", 7) || !strncmp(line, "method return", 13))
    {
        char *p = strstr(line, " path=");

        memset(ps, 0, sizeof(*ps));
        ps->snapshot = line[0] == 'm';
        ps->removed = strstr(line, "member=InterfacesRemoved") != NULL;
        if (p)
        {
            p += 6;
            snprintf(ps->path, sizeof(ps->path), "%.*s", (int)strcspn(p, "; "), p);
        }
        return;
    }

    if (unquote(line, "object path \"", ps->path, sizeof(ps->path)))
    {
        ps->iface[0] = ps->key[0] = '\0';
        return;
    }

    if (unquote(line, "string \"", text, sizeof(text)))
    {
        if (!strncmp(text, "org.bluez.", 10))
        {
            strlcpy(ps->iface, text, sizeof(ps->iface));
            ps->key[0] = '\0';
            if (ps->removed && !strcmp(text, "org.bluez.MediaPlayer1"))
            {
                pthread_mutex_lock(&rx_mtx);
                if (!strcmp(player_path, ps->path))
                {
                    clear_player_locked();
                    bump_locked();
                }
                if (!strcmp(active_player, ps->path))
                    active_player[0] = '\0';
                pthread_mutex_unlock(&rx_mtx);
            }
        }
        else
        {
            strlcpy(ps->key, text, sizeof(ps->key));
        }
        return;
    }

    if (!strncmp(line, "variant", 7))
        parse_value(ps, trim(line + 7));
}

static void dm_stop(void)
{
    hiby_bt_kill(dm_pid, dm_fd);
    dm_pid = -1;
    dm_fd = -1;
    dm_len = 0;
}

static void dm_start(void)
{
    static char *const argv[] = {
        "dbus-monitor", "--system",
        "type='signal',sender='org.bluez',"
            "interface='org.freedesktop.DBus.Properties',member='PropertiesChanged'",
        "type='signal',sender='org.bluez',"
            "interface='org.freedesktop.DBus.ObjectManager'",
        NULL
    };
    int fd;
    pid_t pid;

    dm_restart_at = 0;
    pid = hiby_bt_spawn(argv, &fd);
    if (pid < 0)
    {
        dm_restart_at = now_ms() + dm_backoff_ms;
        return;
    }

    dm_pid = pid;
    dm_fd = fd;
    dm_len = 0;
    dm_started_at = now_ms();
    memset(&dm_parse, 0, sizeof(dm_parse));
}

static void dm_died(void)
{
    if (now_ms() - dm_started_at > 30000)
        dm_backoff_ms = 1000;
    else
        dm_backoff_ms = MIN(dm_backoff_ms * 2, 60000);

    dm_stop();
    dm_restart_at = now_ms() + dm_backoff_ms;
}

/* What there is already: a sender's player that was there before */
static void dm_snapshot(void)
{
    static char out[65536];
    struct dbus_parse ps;
    char *save = NULL;

    if (hiby_bt_exec("exec dbus-send --system --print-reply --dest=org.bluez / "
                     "org.freedesktop.DBus.ObjectManager.GetManagedObjects",
                     out, sizeof(out), RX_EXEC_TIMEOUT_MS) != 0)
        return;

    memset(&ps, 0, sizeof(ps));
    ps.snapshot = true;
    for (char *line = strtok_r(out, "\n", &save); line;
         line = strtok_r(NULL, "\n", &save))
        parse_line(&ps, line);
}

/* ======================================================================
 * Manager thread
 * ====================================================================== */

bool bt_rx_mgr_active(void)
{
    return mgr_active;
}

int bt_rx_mgr_fd(void)
{
    return mgr_active ? dm_fd : -1;
}

int bt_rx_mgr_timeout(void)
{
    long long now;

    if (!mgr_active || !dm_restart_at)
        return -1;
    now = now_ms();
    return dm_restart_at <= now ? 0 : (int)MIN(dm_restart_at - now, 60000);
}

void bt_rx_mgr_read(void)
{
    for (;;)
    {
        ssize_t n = read(dm_fd, dm_buf + dm_len, sizeof(dm_buf) - 1 - dm_len);

        if (n < 0)
        {
            if (errno == EINTR)
                continue;
            if (errno != EAGAIN)
                dm_died();
            return;
        }
        if (n == 0)
        {
            dm_died();
            return;
        }

        dm_len += n;
        dm_buf[dm_len] = '\0';

        char *start = dm_buf;
        char *nl;
        while ((nl = strchr(start, '\n')) != NULL)
        {
            *nl = '\0';
            parse_line(&dm_parse, start);
            start = nl + 1;
        }

        dm_len = strlen(start);
        if (dm_len >= sizeof(dm_buf) - 1)
            dm_len = 0; /* overlong line, drop it */
        else
            memmove(dm_buf, start, dm_len + 1);
    }
}

static void send_method(const char *path, bool player, const char *method)
{
    char cmd[256];

    /* No player: the older interface still sends the key */
    snprintf(cmd, sizeof(cmd),
             "exec dbus-send --system --type=method_call --dest=org.bluez '%s' %s.%s",
             path, player ? "org.bluez.MediaPlayer1" : "org.bluez.MediaControl1", method);
    hiby_bt_exec(cmd, NULL, 0, 2000);
}

static void run_ctl(enum hiby_bt_rx_ctl ctl)
{
    static bool seek_was_playing;
    char path[128];
    char mac_u[HIBY_BT_MAC_LEN];
    const char *method = NULL;
    bool player, playing;

    pthread_mutex_lock(&rx_mtx);
    player = rx.has_player && player_path[0];
    playing = rx.status == HIBY_BT_RX_PLAYING || rx.status == HIBY_BT_RX_SEEKING ||
              ((rx.status == HIBY_BT_RX_UNKNOWN || rx.status == HIBY_BT_RX_STOPPED) &&
               rx.connected && TIME_BEFORE(current_tick, rx_data_tick + HZ));
    if (player)
        snprintf(path, sizeof(path), "%s", player_path);
    else if (rx.connected)
    {
        mac_underscore(rx.mac, mac_u);
        snprintf(path, sizeof(path), "/org/bluez/hci0/dev_%s", mac_u);
    }
    else
        path[0] = '\0';

    switch (ctl)
    {
        case HIBY_BT_RX_CTL_PLAY_PAUSE:
            method = playing ? "Pause" : "Play";
            /* Shown at once; the sender's own report follows */
            if (player && (rx.status == HIBY_BT_RX_PLAYING || rx.status == HIBY_BT_RX_PAUSED))
            {
                rx.position_ms = position_now_locked();
                rx.position_tick = current_tick;
                rx.status = playing ? HIBY_BT_RX_PAUSED : HIBY_BT_RX_PLAYING;
                bump_locked();
            }
            break;
        case HIBY_BT_RX_CTL_NEXT:      method = "Next"; break;
        case HIBY_BT_RX_CTL_PREV:      method = "Previous"; break;
        case HIBY_BT_RX_CTL_FFWD:
        case HIBY_BT_RX_CTL_REWIND:
            method = ctl == HIBY_BT_RX_CTL_FFWD ? "FastForward" : "Rewind";
            if (rx.status != HIBY_BT_RX_SEEKING)
                seek_was_playing = playing;
            /* The time we show means nothing until the seek is over */
            if (player && rx.status != HIBY_BT_RX_UNKNOWN)
            {
                rx.position_ms = position_now_locked();
                rx.position_tick = current_tick;
                rx.status = HIBY_BT_RX_SEEKING;
                bump_locked();
            }
            break;
        case HIBY_BT_RX_CTL_STOP_SEEK:
            break;
        default:
            break;
    }
    pthread_mutex_unlock(&rx_mtx);

    if (!path[0])
        return;

    if (ctl == HIBY_BT_RX_CTL_STOP_SEEK)
    {
        /* Any call ends the seek. Senders (Windows at least) report where
         * they are only when their play status changes, not after a seek:
         * a quick pause makes them tell, then play on if it was playing. */
        send_method(path, player, "Pause");
        if (seek_was_playing)
        {
            usleep(200000);
            send_method(path, player, "Play");
        }
        return;
    }

    if (method)
        send_method(path, player, method);
}

void bt_rx_mgr_work(void)
{
    if (!mgr_active)
        return;

    if (dm_restart_at && now_ms() >= dm_restart_at)
        dm_start();

    for (;;)
    {
        enum hiby_bt_rx_ctl ctl;

        pthread_mutex_lock(&rx_mtx);
        if (!ctl_count)
        {
            pthread_mutex_unlock(&rx_mtx);
            break;
        }
        ctl = ctl_queue[0];
        memmove(ctl_queue, ctl_queue + 1, --ctl_count * sizeof(ctl_queue[0]));
        pthread_mutex_unlock(&rx_mtx);

        run_ctl(ctl);
    }

    if (player_refresh)
    {
        static char out[8192];
        char path[sizeof(active_player)];
        char cmd[256];
        struct dbus_parse ps;
        char *save = NULL;

        pthread_mutex_lock(&rx_mtx);
        player_refresh = false;
        strlcpy(path, active_player, sizeof(path));
        pthread_mutex_unlock(&rx_mtx);

        snprintf(cmd, sizeof(cmd),
                 "exec dbus-send --system --print-reply --dest=org.bluez '%s' "
                 "org.freedesktop.DBus.Properties.GetAll string:org.bluez.MediaPlayer1",
                 path);
        if (path[0] && hiby_bt_exec(cmd, out, sizeof(out), RX_EXEC_TIMEOUT_MS) == 0)
        {
            memset(&ps, 0, sizeof(ps));
            ps.snapshot = true;
            strlcpy(ps.path, path, sizeof(ps.path));
            strlcpy(ps.iface, "org.bluez.MediaPlayer1", sizeof(ps.iface));
            for (char *line = strtok_r(out, "\n", &save); line;
                 line = strtok_r(NULL, "\n", &save))
                if (strncmp(line, "method return", 13))
                    parse_line(&ps, line);
        }
    }

    while (trust_count > 0)
    {
        char args[64];
        char *mac = trust_queue[--trust_count];

        snprintf(args, sizeof(args), "trust %s", mac);
        ctl_run(args, 5000);
        if (trusted_count < RX_TRUST_MAX)
            snprintf(trusted[trusted_count++], HIBY_BT_MAC_LEN, "%s", mac);
    }

    if (rx_details_stale)
    {
        char mac[HIBY_BT_MAC_LEN];
        bool connected;

        rx_details_stale = false;
        pthread_mutex_lock(&rx_mtx);
        connected = rx.connected;
        snprintf(mac, sizeof(mac), "%s", rx.mac);
        pthread_mutex_unlock(&rx_mtx);
        if (connected)
            fetch_details(mac, false);
    }
}

void bt_rx_mgr_pcm_added(const char *mac)
{
    bool same;

    if (!mgr_active)
        return;

    pthread_mutex_lock(&rx_mtx);
    if (rx.connected && strcasecmp(rx.mac, mac))
    {
        /* One sender at a time */
        pthread_mutex_unlock(&rx_mtx);
        return;
    }
    same = rx.connected;
    if (!same)
    {
        /* A player seen before belongs to whoever it belongs to */
        char pmac[HIBY_BT_MAC_LEN];
        if (player_path[0] && (!path_mac(player_path, pmac) || strcasecmp(pmac, mac)))
            clear_player_locked();
        if (active_player[0] && (!path_mac(active_player, pmac) || strcasecmp(pmac, mac)))
            active_player[0] = '\0';
        rx.connected = true;
        snprintf(rx.mac, sizeof(rx.mac), "%s", mac);
        rx.name[0] = '\0';
        rx.codec[0] = '\0';
        rx.rate = 0;
        if (strcasecmp(volume_mac, mac))
            rx.volume = -1;
        bump_locked();
    }
    pthread_mutex_unlock(&rx_mtx);

    if (same && pump_running())
        return;

    pump_start(mac);
    queue_trust(mac);
    fetch_details(mac, !same);
}

void bt_rx_mgr_pcm_removed(const char *mac)
{
    pthread_mutex_lock(&rx_mtx);
    if (!rx.connected || strcasecmp(rx.mac, mac))
    {
        pthread_mutex_unlock(&rx_mtx);
        return;
    }
    rx.connected = false;
    rx.codec[0] = '\0';
    rx.rate = 0;
    bump_locked();
    pthread_mutex_unlock(&rx_mtx);

    pump_stop();
    rx_rate = 0;
}

void bt_rx_mgr_sync_pcms(char macs[][HIBY_BT_MAC_LEN], int count)
{
    char cur[HIBY_BT_MAC_LEN];
    bool connected;

    if (!mgr_active)
        return;

    pthread_mutex_lock(&rx_mtx);
    connected = rx.connected;
    snprintf(cur, sizeof(cur), "%s", rx.mac);
    pthread_mutex_unlock(&rx_mtx);

    if (connected)
    {
        for (int i = 0; i < count; i++)
        {
            if (!strcasecmp(macs[i], cur))
            {
                if (!pump_running())
                    bt_rx_mgr_pcm_added(cur);
                return;
            }
        }
        bt_rx_mgr_pcm_removed(cur);
    }

    if (count > 0)
        bt_rx_mgr_pcm_added(macs[0]);
}

int bt_rx_mgr_start(void)
{
    char sink_cmd[384];
    char bin[128];
    char out[1024];
    char name[HIBY_BT_NAME_LEN] = "";
    pid_t pid;
    size_t len;

    if (mgr_active)
        return HIBY_BT_OK;

    /* BlueALSA as the system runs it, to put it back that way */
    pid = find_pid("bluealsa");
    if (pid <= 0 || !read_cmdline(pid, restore_cmd, sizeof(restore_cmd)) ||
        (strstr(restore_cmd, "a2dp-sink") && !strstr(restore_cmd, "a2dp-source")))
        snprintf(restore_cmd, sizeof(restore_cmd), "%s", RX_DEFAULT_BLUEALSA);

    len = strcspn(restore_cmd, " ");
    snprintf(bin, sizeof(bin), "%.*s", (int)len, restore_cmd);

    pthread_mutex_lock(&rx_mtx);
    memset(&rx, 0, sizeof(rx));
    rx.volume = -1;
    clear_player_locked();
    active_player[0] = '\0';
    volume_mac[0] = '\0';
    player_refresh = false;
    ctl_count = 0;
    bump_locked();
    pthread_mutex_unlock(&rx_mtx);
    trust_count = 0;
    trusted_count = 0;
    rx_rate = 0;
    rx_audio_up = false;

    mgr_active = true;

    /* Sink only, so nothing mistakes us for a source. SBC, AAC and LDAC
     * are on by default, aptX (HD) added. Keep this set stable: a sender
     * caches our endpoints, and one it can no longer use makes it loop
     * connecting and dropping until it's paired anew.
     * The shim keeps BlueALSA's aptX decoder in step when a sender splits
     * its packets mid word (see bt-rx-aptx-shim.c). Without it aptX still
     * plays, if one such sender stutters. */
    snprintf(sink_cmd, sizeof(sink_cmd), "%s%s -p a2dp-sink -c aptX -c aptX-HD",
             aptx_shim_write() ? "LD_PRELOAD=" RX_APTX_SHIM " " : "", bin);
    if (!bluealsa_start(sink_cmd))
    {
        snprintf(sink_cmd, sizeof(sink_cmd), "%s -p a2dp-sink", bin);
        if (!bluealsa_start(sink_cmd))
        {
            mgr_active = false;
            bluealsa_start(restore_cmd);
            unlink(RX_APTX_SHIM);
            return HIBY_BT_ERR_UNAVAILABLE;
        }
    }

    hiby_bt_exec("bluetoothctl discoverable-timeout 0; bluetoothctl pairable on; "
                 "bluetoothctl discoverable on", NULL, 0, 8000);

    if (hiby_bt_exec("exec bluetoothctl show", out, sizeof(out),
                     RX_EXEC_TIMEOUT_MS) == 0)
        find_value(out, "Alias:", name, sizeof(name));

    dm_backoff_ms = 1000;
    dm_start();
    dm_snapshot();

    pthread_mutex_lock(&rx_mtx);
    rx.active = true;
    snprintf(rx.local_name, sizeof(rx.local_name), "%s", name);
    bump_locked();
    pthread_mutex_unlock(&rx_mtx);

    return HIBY_BT_OK;
}

void bt_rx_mgr_stop(void)
{
    char mac[HIBY_BT_MAC_LEN] = "";
    char args[64];

    if (!mgr_active)
        return;

    pump_stop();
    dm_stop();
    dm_restart_at = 0;
    mgr_active = false;
    rx_rate = 0;

    pthread_mutex_lock(&rx_mtx);
    if (rx.connected)
        snprintf(mac, sizeof(mac), "%s", rx.mac);
    memset(&rx, 0, sizeof(rx));
    rx.volume = -1;
    clear_player_locked();
    active_player[0] = '\0';
    volume_mac[0] = '\0';
    player_refresh = false;
    ctl_count = 0;
    bump_locked();
    pthread_mutex_unlock(&rx_mtx);

    /* Let the sender know right away, so it plays on its own again */
    if (mac[0])
    {
        snprintf(args, sizeof(args), "disconnect %s", mac);
        ctl_run(args, 10000);
    }
    ctl_run("discoverable off", 5000);

    bluealsa_start(restore_cmd);
    unlink(RX_APTX_SHIM);
}

/* ======================================================================
 * UI side
 * ====================================================================== */

unsigned int hiby_bt_rx_generation(void)
{
    return rx_gen;
}

void hiby_bt_rx_get_info(struct hiby_bt_rx_info *info)
{
    pthread_mutex_lock(&rx_mtx);
    *info = rx;
    pthread_mutex_unlock(&rx_mtx);

    info->streaming = info->connected && rx_audio_up &&
                      TIME_BEFORE(current_tick, rx_data_tick + HZ);
}

void hiby_bt_rx_control(enum hiby_bt_rx_ctl ctl)
{
    bool queued = false;

    pthread_mutex_lock(&rx_mtx);
    if (rx.active && ctl_count < RX_CTL_QUEUE)
    {
        ctl_queue[ctl_count++] = ctl;
        queued = true;
    }
    pthread_mutex_unlock(&rx_mtx);

    if (queued)
        hiby_bt_wake();
}
