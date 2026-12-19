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
 * BlueZ answers AVRCP from an MPRIS player registered with it: title,
 * artist, album, genre, track number, length, play status, position (BlueZ
 * moves it on by itself while playing), repeat and shuffle. That player is
 * - our own (bt-mpris-hiby.c), by default;
 * - or, with HAVE_BT_AVRCP_SYS_SERVER, the one the stock sys_server daemon
 *   registers, kept up to date with BT:METADATA, BT:PLAYER_STATUS and
 *   BT:POSITION (see sys-server-hiby.h). That's only title, artist, album,
 *   length, status and position, and sys_server has its say over it too.
 * The protocols were learned from compas-player's and sonix-player's HiBy
 * support.
 *
 * Nothing in the playback code is changed for this:
 * - the track comes from PLAYBACK_EVENT_TRACK_CHANGE (audio thread), which
 *   copies what's needed under a mutex and wakes the manager thread;
 * - play status and position are read by the Bluetooth manager thread
 *   (bt-hiby.c) every POLL_MS: audio_status() and the playing track's
 *   elapsed time are plain reads. A position off from where playing would
 *   have put it is a seek.
 * Repeat and shuffle are plain reads of the settings, as often.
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
#include "settings.h"
#include "bt-hiby.h"
#include "bt-avrcp-hiby.h"
#ifdef HAVE_BT_AVRCP_SYS_SERVER
#include "sys-server-hiby.h"
#endif

/* How often play status and position are checked while a sink is
 * connected: well within what a headset shows, and nothing next to
 * streaming the audio itself */
#define POLL_MS     500
/* A position this far from where playing would have put it is a seek */
#define SEEK_MS     2000
/* Couldn't send: try again after */
#define RETRY_MS    3000
#ifdef HAVE_BT_AVRCP_SYS_SERVER
/* At its first Bluetooth power-on after boot, sys_server registers its
 * player and some 2 s later sets its own play status and position on it,
 * over what we sent if the sink connected right away. So everything goes
 * out once more this long after a sink connects. */
#define RESEND_MS   3000
#endif

/* ---- shared ---- */

static pthread_mutex_t mtx = PTHREAD_MUTEX_INITIALIZER;
static struct bt_avrcp_track meta;              /* mtx */
static bool have_meta;                          /* mtx */
static bool meta_changed;                       /* mtx */
/* The playing track's mp3entry (playback's static PLAYING_ID3 slot) */
static const struct mp3entry * volatile playing;
static volatile int active;                     /* a sink is routed */
/* Asked for by a remote, -1 if nothing */
static volatile int req_repeat = -1;
static volatile int req_shuffle = -1;
static volatile int req_post;                   /* for the button tick */

/* ---- manager thread only ---- */

static int pending;             /* BT_AVRCP_* still to send */
static int sent_status = -1;    /* AUDIO_STATUS_PLAY/PAUSE bits */
static int sent_repeat = -1;
static int sent_shuffle = -1;
static unsigned long last_elapsed;
static long long last_poll_at;
static long long next_poll_at;
#ifdef HAVE_BT_AVRCP_SYS_SERVER
static long long resend_at;
#endif

static long long now_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (long long)ts.tv_sec * 1000 + ts.tv_nsec / 1000000;
}

/* ---- playback side (audio thread) ---- */

/* Anything that isn't valid UTF-8 becomes '?': D-Bus drops the connection
 * of a client that sends a string that isn't. */
static void fix_utf8(char *s)
{
    unsigned char *p = (unsigned char *)s;

    while (*p)
    {
        unsigned long cp;
        int n, i;

        if (*p < 0x80)
        {
            /* Tabs and line breaks separate sys_server's fields */
            if (*p == '\t' || *p == '\r' || *p == '\n')
                *p = ' ';
            p++;
            continue;
        }

        if ((*p & 0xe0) == 0xc0)
            n = 1, cp = *p & 0x1f;
        else if ((*p & 0xf0) == 0xe0)
            n = 2, cp = *p & 0x0f;
        else if ((*p & 0xf8) == 0xf0)
            n = 3, cp = *p & 0x07;
        else
            goto bad;

        for (i = 1; i <= n; i++)
        {
            if ((p[i] & 0xc0) != 0x80)  /* also stops at the end */
                goto bad;
            cp = cp << 6 | (p[i] & 0x3f);
        }
        if (cp < (n == 1 ? 0x80UL : n == 2 ? 0x800UL : 0x10000UL) ||
            cp > 0x10ffff || (cp >= 0xd800 && cp <= 0xdfff))
            goto bad;
        p += n + 1;
        continue;
bad:
        *p++ = '?';
    }
}

/* At most size-1 bytes of src, cut between UTF-8 characters */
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
    fix_utf8(dst);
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
    struct bt_avrcp_track m;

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
    m.tracknum = id3->tracknum;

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
#ifndef HAVE_BT_AVRCP_SYS_SERVER
    bt_mpris_init();
#endif
}

/* ---- any thread ---- */

static void read_state(struct bt_avrcp_state *s, const struct mp3entry *id3)
{
    s->status = audio_status() & (AUDIO_STATUS_PLAY | AUDIO_STATUS_PAUSE);
    s->seeking = 0;
    s->elapsed = id3 && s->status ? id3->elapsed : 0;
    s->repeat = global_settings.repeat_mode;
    s->shuffle = global_settings.playlist_shuffle;
}

bool bt_avrcp_snapshot(struct bt_avrcp_track *t, struct bt_avrcp_state *s)
{
    bool have;

    pthread_mutex_lock(&mtx);
    have = have_meta;
    if (have)
        *t = meta;
    pthread_mutex_unlock(&mtx);

    read_state(s, playing);
    return have;
}

void bt_avrcp_request(int repeat, int shuffle)
{
    if (repeat >= 0)
        req_repeat = repeat;
    if (shuffle >= 0)
        req_shuffle = shuffle;
    __sync_lock_test_and_set(&req_post, 1);
}

bool hiby_bt_avrcp_take_post(void)
{
    return req_post && __sync_lock_test_and_set(&req_post, 0);
}

bool hiby_bt_avrcp_take_request(int *repeat, int *shuffle)
{
    *repeat = __sync_lock_test_and_set(&req_repeat, -1);
    *shuffle = __sync_lock_test_and_set(&req_shuffle, -1);
    return *repeat >= 0 || *shuffle >= 0;
}

/* ---- manager thread ---- */

#ifdef HAVE_BT_AVRCP_SYS_SERVER
static bool send_cmd(const char *cmd)
{
    char reply[32];

    return hiby_sys_server_command(cmd, reply, sizeof(reply)) == 0 &&
           strstr(reply, "OK");
}

static bool send_meta(const struct bt_avrcp_track *m)
{
    char cmd[sizeof("BT:METADATA:") + 3 * BT_AVRCP_TEXT_LEN +
             BT_AVRCP_GENRE_LEN + 16];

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

/* What couldn't be sent. Repeat and shuffle: sys_server has no command. */
static int send_state(int todo, const struct bt_avrcp_track *m,
                      const struct bt_avrcp_state *s)
{
    int failed = 0;

    if ((todo & BT_AVRCP_META) && !send_meta(m))
        failed |= BT_AVRCP_META;
    if ((todo & BT_AVRCP_STATUS) && !send_status(s->status))
        failed |= BT_AVRCP_STATUS;
    if ((todo & BT_AVRCP_POS) && !send_pos(s->elapsed))
        failed |= BT_AVRCP_POS;
    return failed;
}
#else
static int send_state(int todo, const struct bt_avrcp_track *m,
                      const struct bt_avrcp_state *s)
{
    return bt_mpris_send(todo, (todo & BT_AVRCP_META) ? m : NULL, s) ?
           0 : todo;
}
#endif

void hiby_bt_avrcp_work(bool connected)
{
    struct bt_avrcp_track m;
    struct bt_avrcp_state s;
    const struct mp3entry *id3;
    long long now;
    int todo, failed;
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
        pending = BT_AVRCP_ALL;
        next_poll_at = 0;
#ifdef HAVE_BT_AVRCP_SYS_SERVER
        resend_at = now + RESEND_MS;
#endif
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

#ifdef HAVE_BT_AVRCP_SYS_SERVER
    if (resend_at && now >= resend_at)
    {
        pending |= BT_AVRCP_ALL;
        resend_at = 0;
    }
#endif

    pthread_mutex_lock(&mtx);
    if (meta_changed)
        pending |= BT_AVRCP_META | BT_AVRCP_POS;
    meta_changed = false;
    m = meta;
    meta_ok = have_meta;
    pthread_mutex_unlock(&mtx);

    id3 = playing;
    read_state(&s, id3);

    if (s.status != sent_status)
        pending |= BT_AVRCP_STATUS | BT_AVRCP_POS;
    else if (s.status && last_poll_at)
    {
        /* Seek: not where the time since the last poll would have put it */
        long long expected = (long long)last_elapsed +
            (s.status == AUDIO_STATUS_PLAY ? now - last_poll_at : 0);
        long long diff = (long long)s.elapsed - expected;

        if (diff > SEEK_MS || diff < -SEEK_MS)
        {
            pending |= BT_AVRCP_POS;
#ifndef HAVE_BT_AVRCP_SYS_SERVER
            /* Seeking until the next poll, see bt-mpris-hiby.c */
            pending |= BT_AVRCP_STATUS;
            s.seeking = diff > 0 ? 1 : -1;
#endif
        }
    }
    if (s.repeat != sent_repeat || s.shuffle != sent_shuffle)
        pending |= BT_AVRCP_SETTINGS;
    last_elapsed = s.elapsed;
    last_poll_at = now;

    todo = pending;
    pending = 0;
    if (!meta_ok)
        todo &= ~BT_AVRCP_META;
    if (!s.status || !id3)
        todo &= ~BT_AVRCP_POS;
    if (!todo)
        return;

    failed = send_state(todo, &m, &s);

    if ((todo & ~failed) & BT_AVRCP_STATUS)
        sent_status = s.seeking ? -1 : s.status;  /* -1: send it again */
    if ((todo & ~failed) & BT_AVRCP_SETTINGS)
    {
        sent_repeat = s.repeat;
        sent_shuffle = s.shuffle;
    }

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
