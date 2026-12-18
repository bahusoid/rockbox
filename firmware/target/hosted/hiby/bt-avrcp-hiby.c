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

/* Track info for Bluetooth headsets and cars (AVRCP target).
 *
 * The stock sys_server daemon registers an MPRIS player with BlueZ, and
 * BlueZ answers AVRCP from it: title, artist, album, length, play status
 * and position (BlueZ moves the position on by itself while playing). We
 * only keep that player up to date with BT:METADATA, BT:PLAYER_STATUS and
 * BT:POSITION, see sys-server-hiby.h. The protocol was learned from
 * compas-player's and sonix-player's HiBy support.
 *
 * Nothing in the playback code is changed for this:
 * - the track comes from PLAYBACK_EVENT_TRACK_CHANGE (audio thread), which
 *   copies what's needed under a mutex and wakes the manager thread;
 * - play status and position are read by the Bluetooth manager thread
 *   (bt-hiby.c) every POLL_MS: audio_status() and the playing track's
 *   elapsed time are plain reads. A position off from where playing would
 *   have put it is a seek.
 * The manager thread does the sending, and all of it only while audio goes
 * to a Bluetooth sink. Nothing runs otherwise. */

#include "config.h"

#include <pthread.h>
#include <stdio.h>
#include <string.h>
#include <time.h>

#include "audio.h"
#include "events.h"
#include "appevents.h"
#include "metadata.h"
#include "bt-hiby.h"
#include "sys-server-hiby.h"

/* sys_server keeps title, artist and album in 128 bytes, genre in 64 */
#define TEXT_LEN    128
#define GENRE_LEN   64
/* How often play status and position are checked while a sink is
 * connected: well within what a headset shows, and nothing next to
 * streaming the audio itself */
#define POLL_MS     500
/* A position this far from where playing would have put it is a seek */
#define SEEK_MS     2000
/* sys_server didn't answer: try again after */
#define RETRY_MS    3000
/* At its first Bluetooth power-on after boot, sys_server registers its
 * player and some 2 s later sets its own play status and position on it,
 * over what we sent if the sink connected right away. So everything goes
 * out once more this long after a sink connects. */
#define RESEND_MS   3000

enum
{
    SEND_META   = 1,
    SEND_STATUS = 2,
    SEND_POS    = 4,
    SEND_ALL    = SEND_META | SEND_STATUS | SEND_POS,
};

struct track_meta
{
    char title[TEXT_LEN];
    char artist[TEXT_LEN];
    char album[TEXT_LEN];
    char genre[GENRE_LEN];
    unsigned long length;       /* ms, 0 if unknown */
};

/* ---- shared ---- */

static pthread_mutex_t mtx = PTHREAD_MUTEX_INITIALIZER;
static struct track_meta meta;                  /* mtx */
static bool have_meta;                          /* mtx */
static bool meta_changed;                       /* mtx */
/* The playing track's mp3entry (playback's static PLAYING_ID3 slot) */
static const struct mp3entry * volatile playing;
static volatile int active;                     /* a sink is routed */

/* ---- manager thread only ---- */

static int pending;             /* SEND_* still to do */
static int sent_status = -1;    /* AUDIO_STATUS_PLAY/PAUSE bits */
static unsigned long last_elapsed;
static long long last_poll_at;
static long long next_poll_at;
static long long resend_at;

static long long now_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (long long)ts.tv_sec * 1000 + ts.tv_nsec / 1000000;
}

/* ---- playback side (audio thread) ---- */

/* At most size-1 bytes of src, cut between UTF-8 characters. Tabs and
 * line breaks separate the protocol's fields, so they become spaces. */
static void copy_text(char *dst, size_t size, const char *src, size_t len)
{
    if (len >= size)
    {
        len = size - 1;
        while (len > 0 && ((unsigned char)src[len] & 0xc0) == 0x80)
            len--;
    }

    memcpy(dst, src, len);
    dst[len] = '\0';

    for (char *p = dst; *p; p++)
        if (*p == '\t' || *p == '\r' || *p == '\n')
            *p = ' ';
}

static void copy_tag(char *dst, size_t size, const char *tag)
{
    if (!tag)
        tag = "";
    copy_text(dst, size, tag, strlen(tag));
}

/* No title tag: the file name without its extension, as the WPS shows */
static void copy_file_title(char *dst, size_t size, const char *path)
{
    const char *name = strrchr(path, '/');
    const char *dot;

    name = name ? name + 1 : path;
    dot = strrchr(name, '.');
    copy_text(dst, size, name, dot && dot != name ? (size_t)(dot - name)
                                                  : strlen(name));
}

static void track_changed(unsigned short id, void *data)
{
    const struct track_event *te = data;
    const struct mp3entry *id3 = te->id3;
    struct track_meta m;

    (void)id;

    if (!(te->flags & TEF_CURRENT) || !id3 || !id3->path[0])
        return;

    if (id3->title && id3->title[0])
        copy_tag(m.title, sizeof(m.title), id3->title);
    else
        copy_file_title(m.title, sizeof(m.title), id3->path);
    copy_tag(m.artist, sizeof(m.artist),
             id3->artist && id3->artist[0] ? id3->artist : id3->albumartist);
    copy_tag(m.album, sizeof(m.album), id3->album);
    copy_tag(m.genre, sizeof(m.genre), id3->genre_string);
    m.length = id3->length;

    pthread_mutex_lock(&mtx);
    memcpy(&meta, &m, sizeof(m));
    have_meta = true;
    meta_changed = true;
    playing = id3;
    pthread_mutex_unlock(&mtx);

    if (active)
        hiby_bt_wake();
}

void hiby_bt_avrcp_init(void)
{
    add_event(PLAYBACK_EVENT_TRACK_CHANGE, track_changed);
}

/* ---- manager thread ---- */

static bool send_cmd(const char *cmd)
{
    char reply[32];

    return hiby_sys_server_command(cmd, reply, sizeof(reply)) == 0 &&
           strstr(reply, "OK");
}

static bool send_meta(const struct track_meta *m)
{
    char cmd[sizeof("BT:METADATA:") + 3 * TEXT_LEN + GENRE_LEN + 16];

    snprintf(cmd, sizeof(cmd), "BT:METADATA:%s\t%s\t%s\t%s\t%lu",
             m->title, m->artist, m->album, m->genre, m->length);
    return send_cmd(cmd);
}

static bool send_status(int status)
{
    const char *str = (status & AUDIO_STATUS_PAUSE) ? "paused" :
                      (status & AUDIO_STATUS_PLAY)  ? "playing" : "stopped";
    char cmd[40];

    snprintf(cmd, sizeof(cmd), "BT:PLAYER_STATUS:%s", str);
    return send_cmd(cmd);
}

static bool send_pos(unsigned long pos)
{
    char cmd[40];

    snprintf(cmd, sizeof(cmd), "BT:POSITION:%lu", pos);
    return send_cmd(cmd);
}

void hiby_bt_avrcp_work(bool connected)
{
    struct track_meta m;
    const struct mp3entry *id3;
    unsigned long elapsed = 0;
    long long now;
    int status, todo, failed = 0;
    bool meta_ok;

    if (!connected)
    {
        active = 0;
        return;
    }

    now = now_ms();

    if (!active)
    {
        /* A new sink: tell it everything */
        active = 1;
        pending = SEND_ALL;
        next_poll_at = 0;
        resend_at = now + RESEND_MS;
    }

    if (now < next_poll_at)
    {
        /* Only a track change can't wait for the next poll */
        pthread_mutex_lock(&mtx);
        meta_ok = meta_changed;
        pthread_mutex_unlock(&mtx);
        if (!meta_ok)
            return;
    }
    next_poll_at = now + POLL_MS;

    if (resend_at && now >= resend_at)
    {
        pending |= SEND_ALL;
        resend_at = 0;
    }

    pthread_mutex_lock(&mtx);
    if (meta_changed)
        pending |= SEND_META | SEND_POS;
    meta_changed = false;
    m = meta;
    meta_ok = have_meta;
    pthread_mutex_unlock(&mtx);

    status = audio_status() & (AUDIO_STATUS_PLAY | AUDIO_STATUS_PAUSE);
    id3 = playing;
    if (id3 && status)
        elapsed = id3->elapsed;

    if (status != sent_status)
        pending |= SEND_STATUS | SEND_POS;
    else if (status && last_poll_at)
    {
        /* Seek: not where the time since the last poll would have put it */
        long long expected = (long long)last_elapsed +
            (status == AUDIO_STATUS_PLAY ? now - last_poll_at : 0);
        long long diff = (long long)elapsed - expected;

        if (diff > SEEK_MS || diff < -SEEK_MS)
            pending |= SEND_POS;
    }
    last_elapsed = elapsed;
    last_poll_at = now;

    todo = pending;
    pending = 0;
    if (!meta_ok)
        todo &= ~SEND_META;
    if (!status || !id3)
        todo &= ~SEND_POS;

    if ((todo & SEND_META) && !send_meta(&m))
        failed |= SEND_META;
    if (todo & SEND_STATUS)
    {
        if (send_status(status))
            sent_status = status;
        else
            failed |= SEND_STATUS;
    }
    if ((todo & SEND_POS) && !send_pos(elapsed))
        failed |= SEND_POS;

    if (failed)
    {
        pending |= failed;
        next_poll_at = now + RETRY_MS;
    }
}

int hiby_bt_avrcp_timeout(void)
{
    long long left;

    if (!active)
        return -1;

    left = next_poll_at - now_ms();
    return left > 0 ? (int)left : 0;
}
