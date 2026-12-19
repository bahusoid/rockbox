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

/* Our own MPRIS player, registered with BlueZ (org.bluez.Media1
 * RegisterPlayer), which answers AVRCP from it. As compas-player and
 * sonix-player do on HiBy players.
 *
 * What BlueZ 5.54 (profiles/audio/media.c) does with it:
 * - it never reads our properties: it takes them from the RegisterPlayer
 *   call and from our PropertiesChanged signals, nothing else. So the
 *   registration carries the current state, and every change is signalled.
 * - it moves the position on by itself while the status is Playing.
 * - a new position goes to remotes as a play status change to
 *   forward-seek or reverse-seek, and back. Remotes then ask for the
 *   position. Newer BlueZ remotes (5.6x on) only look at the status they
 *   get when they subscribe again right after, though, which is back to
 *   Playing by then: nothing changed for them. So the status says
 *   forward-seek or reverse-seek for real, until the next poll.
 * - repeat and shuffle are AVRCP player settings only if LoopStatus and
 *   Shuffle came with the registration. A remote changing one is a
 *   Properties.Set call here; BlueZ keeps showing the old value until we
 *   signal the new one.
 * - with CanControl false (the default) it doesn't call us for play,
 *   pause, next... but hands those buttons to its uinput device, the same
 *   input node Rockbox reads anyway (button-r1.c).
 * - for new AVRCP sessions it uses the first player registered on the
 *   adapter. The stock sys_server registers its own as soon as the adapter
 *   is powered, so ours goes in before: when the adapter appears
 *   (InterfacesAdded), which is before Rockbox powers it.
 *
 * The thread here only waits on the bus socket: for BlueZ coming and going
 * and for the rare Set from a remote. Nothing wakes it otherwise. The
 * signals are sent from the Bluetooth manager thread (bt-avrcp-hiby.c). */

#include "config.h"

#include <pthread.h>
#include <signal.h>
#include <string.h>
#include <unistd.h>

#include "debug.h"
#include "audio.h"
#include "settings.h"
#include "bt-avrcp-hiby.h"
#include "dbus-hiby.h"

#define PLAYER_PATH     "/org/rockbox/player"
#define PLAYER_IFACE    "org.mpris.MediaPlayer2.Player"
#define PROPS_IFACE     "org.freedesktop.DBus.Properties"
#define BLUEZ           "org.bluez"
#define ADAPTER_PATH    "/org/bluez/hci0"
#define MEDIA_IFACE     "org.bluez.Media1"
#define OM_IFACE        "org.freedesktop.DBus.ObjectManager"
#define BUS             "org.freedesktop.DBus"

#define ERR_UNKNOWN_METHOD  "org.freedesktop.DBus.Error.UnknownMethod"
#define ERR_UNKNOWN_OBJECT  "org.freedesktop.DBus.Error.UnknownObject"
#define ERR_INVALID_ARGS    "org.freedesktop.DBus.Error.InvalidArgs"

/* Biggest message taken in: a powered adapter's InterfacesAdded is some
 * 3 KB. Untouched pages of it cost nothing. */
static uint8_t rbuf[64 * 1024];
static struct dbus_conn conn = DBUS_CONN_INIT(rbuf);

static volatile int registered;     /* BlueZ has our player */
static uint32_t register_serial;    /* bus thread */

/* ---- properties ---- */

static const char *status_str(const struct bt_avrcp_state *s)
{
    /* Not MPRIS, but BlueZ passes it on to AVRCP as it is */
    if (s->seeking)
        return s->seeking > 0 ? "forward-seek" : "reverse-seek";
    return (s->status & AUDIO_STATUS_PAUSE) ? "Paused" :
           (s->status & AUDIO_STATUS_PLAY)  ? "Playing" : "Stopped";
}

static const char *loop_str(int repeat)
{
    switch (repeat)
    {
    case REPEAT_ONE:
#ifdef AB_REPEAT_ENABLE
    case REPEAT_AB:     /* a part of the track over and over */
#endif
        return "Track";
    case REPEAT_ALL:
    case REPEAT_SHUFFLE:
        return "Playlist";
    default:
        return "None";
    }
}

static void w_strings(struct dbus_w *w, const char *s)
{
    struct dbus_w_array a;

    dbus_w_array_begin(w, "s", &a);
    dbus_w_str(w, s);
    dbus_w_array_end(w, &a);
}

static void w_metadata(struct dbus_w *w, const struct bt_avrcp_track *t)
{
    struct dbus_w_array a;

    dbus_w_array_begin(w, "{sv}", &a);
    dbus_w_entry(w, "mpris:trackid", "o");
    dbus_w_str(w, PLAYER_PATH "/track");
    dbus_w_entry(w, "xesam:title", "s");
    dbus_w_str(w, t->title);
    if (t->artist[0])
    {
        dbus_w_entry(w, "xesam:artist", "as");
        w_strings(w, t->artist);
    }
    if (t->album[0])
    {
        dbus_w_entry(w, "xesam:album", "s");
        dbus_w_str(w, t->album);
    }
    if (t->genre[0])
    {
        dbus_w_entry(w, "xesam:genre", "as");
        w_strings(w, t->genre);
    }
    dbus_w_entry(w, "mpris:length", "x");
    dbus_w_i64(w, (int64_t)t->length * 1000);
    if (t->tracknum > 0)
    {
        dbus_w_entry(w, "xesam:trackNumber", "i");
        dbus_w_i32(w, t->tracknum);
    }
    dbus_w_array_end(w, &a);
}

/* One property's value as a variant. False if there's no such property. */
static bool w_value(struct dbus_w *w, const char *name,
                    const struct bt_avrcp_track *t,
                    const struct bt_avrcp_state *s)
{
    if (!strcmp(name, "Metadata"))
    {
        dbus_w_sig(w, "a{sv}");
        if (t)
            w_metadata(w, t);
        else
        {
            struct dbus_w_array a;
            dbus_w_array_begin(w, "{sv}", &a);
            dbus_w_array_end(w, &a);
        }
    }
    else if (!strcmp(name, "PlaybackStatus"))
    {
        dbus_w_sig(w, "s");
        dbus_w_str(w, status_str(s));
    }
    else if (!strcmp(name, "Position"))
    {
        dbus_w_sig(w, "x");
        dbus_w_i64(w, (int64_t)s->elapsed * 1000);
    }
    else if (!strcmp(name, "LoopStatus"))
    {
        dbus_w_sig(w, "s");
        dbus_w_str(w, loop_str(s->repeat));
    }
    else if (!strcmp(name, "Shuffle"))
    {
        dbus_w_sig(w, "b");
        dbus_w_bool(w, s->shuffle);
    }
    else if (!strcmp(name, "CanControl"))
    {
        dbus_w_sig(w, "b");
        dbus_w_bool(w, false);
    }
    else
        return false;
    return true;
}

static void w_prop(struct dbus_w *w, const char *name,
                   const struct bt_avrcp_track *t,
                   const struct bt_avrcp_state *s)
{
    dbus_w_struct(w);
    dbus_w_str(w, name);
    w_value(w, name, t, s);
}

/* The a{sv} of what's asked for. In BlueZ's order of things: a new track
 * sets its position to 0, so the position comes after it. */
static void w_props(struct dbus_w *w, int what,
                    const struct bt_avrcp_track *t,
                    const struct bt_avrcp_state *s, bool all)
{
    struct dbus_w_array a;

    dbus_w_array_begin(w, "{sv}", &a);
    if ((what & BT_AVRCP_META) && t)
        w_prop(w, "Metadata", t, s);
    if (what & BT_AVRCP_STATUS)
        w_prop(w, "PlaybackStatus", t, s);
    if (what & BT_AVRCP_POS)
        w_prop(w, "Position", t, s);
    if (what & BT_AVRCP_SETTINGS)
    {
        w_prop(w, "LoopStatus", t, s);
        w_prop(w, "Shuffle", t, s);
    }
    if (all)
        w_prop(w, "CanControl", t, s);
    dbus_w_array_end(w, &a);
}

/* ---- manager thread ---- */

bool bt_mpris_send(int what, const struct bt_avrcp_track *t,
                   const struct bt_avrcp_state *s)
{
    static uint8_t buf[2048];
    struct dbus_w w;
    struct dbus_w_array none;

    if (!registered)
        return true;    /* the registration carries the state */

    dbus_w_init(&w, buf, sizeof(buf));
    dbus_w_str(&w, PLAYER_IFACE);
    w_props(&w, what, t, s, false);
    dbus_w_array_begin(&w, "s", &none);
    dbus_w_array_end(&w, &none);

    return dbus_send(&conn, DBUS_SIGNAL, 0, NULL, PLAYER_PATH, PROPS_IFACE,
                     "PropertiesChanged", NULL, 0, "sa{sv}as", &w) != 0;
}

/* ---- bus thread ---- */

static uint8_t wbuf[2048];

static void try_register(void)
{
    struct bt_avrcp_track t;
    struct bt_avrcp_state s;
    struct dbus_w w;
    struct dbus_w_array a;
    bool have = bt_avrcp_snapshot(&t, &s);

    dbus_w_init(&w, wbuf, sizeof(wbuf));
    dbus_w_str(&w, PLAYER_PATH);
    /* w_props() but with the player's name, which BlueZ shows to remotes
     * that browse players */
    dbus_w_array_begin(&w, "{sv}", &a);
    dbus_w_entry(&w, "Identity", "s");
    dbus_w_str(&w, "Rockbox");
    if (have)
        w_prop(&w, "Metadata", &t, &s);
    w_prop(&w, "PlaybackStatus", &t, &s);
    w_prop(&w, "Position", &t, &s);
    w_prop(&w, "LoopStatus", &t, &s);
    w_prop(&w, "Shuffle", &t, &s);
    w_prop(&w, "CanControl", &t, &s);
    dbus_w_array_end(&w, &a);

    register_serial = dbus_send(&conn, DBUS_METHOD_CALL, 0, BLUEZ,
                                ADAPTER_PATH, MEDIA_IFACE, "RegisterPlayer",
                                NULL, 0, "oa{sv}", &w);
}

static void add_match(const char *rule)
{
    struct dbus_w w;

    dbus_w_init(&w, wbuf, sizeof(wbuf));
    dbus_w_str(&w, rule);
    dbus_send(&conn, DBUS_METHOD_CALL, DBUS_NO_REPLY_EXPECTED, BUS,
              "/org/freedesktop/DBus", BUS, "AddMatch", NULL, 0, "s", &w);
}

static void handle_set(const struct dbus_msg *m)
{
    struct dbus_r r = m->body;
    const char *iface = dbus_r_str(&r);
    const char *name = dbus_r_str(&r);
    const char *sig = dbus_r_variant(&r);
    bool ok = false;

    if (!strcmp(iface, PLAYER_IFACE) && !strcmp(name, "LoopStatus") &&
        !strcmp(sig, "s"))
    {
        const char *v = dbus_r_str(&r);
        int repeat = !strcmp(v, "None")     ? REPEAT_OFF :
                     !strcmp(v, "Track")    ? REPEAT_ONE :
                     !strcmp(v, "Playlist") ? REPEAT_ALL : -1;
        ok = !r.err && repeat >= 0;
        if (ok)
            bt_avrcp_request(repeat, -1);
    }
    else if (!strcmp(iface, PLAYER_IFACE) && !strcmp(name, "Shuffle") &&
             !strcmp(sig, "b"))
    {
        bool v = dbus_r_bool(&r);
        ok = !r.err;
        if (ok)
            bt_avrcp_request(-1, v);
    }

    if (ok)
        dbus_reply(&conn, m, NULL, NULL);
    else
        dbus_reply_error(&conn, m, ERR_INVALID_ARGS);
}

static void handle_call(const struct dbus_msg *m)
{
    struct bt_avrcp_track t;
    struct bt_avrcp_state s;
    struct dbus_w w;
    bool have;

    if (strcmp(m->path, PLAYER_PATH))
    {
        dbus_reply_error(&conn, m, ERR_UNKNOWN_OBJECT);
        return;
    }

    if (!strcmp(m->iface, PROPS_IFACE) && !strcmp(m->member, "Set"))
    {
        handle_set(m);
        return;
    }

    if (!strcmp(m->iface, "org.freedesktop.DBus.Peer") &&
        !strcmp(m->member, "Ping"))
    {
        dbus_reply(&conn, m, NULL, NULL);
        return;
    }

    if (strcmp(m->iface, PROPS_IFACE) ||
        (strcmp(m->member, "Get") && strcmp(m->member, "GetAll")))
    {
        dbus_reply_error(&conn, m, ERR_UNKNOWN_METHOD);
        return;
    }

    /* Get and GetAll: BlueZ doesn't ask, but tools like busctl do */
    have = bt_avrcp_snapshot(&t, &s);
    dbus_w_init(&w, wbuf, sizeof(wbuf));

    if (!strcmp(m->member, "GetAll"))
    {
        struct dbus_r r = m->body;
        const char *iface = dbus_r_str(&r);
        struct dbus_w_array a;

        if (!strcmp(iface, PLAYER_IFACE))
            w_props(&w, BT_AVRCP_ALL, have ? &t : NULL, &s, true);
        else
        {
            dbus_w_array_begin(&w, "{sv}", &a);
            dbus_w_array_end(&w, &a);
        }
        dbus_reply(&conn, m, "a{sv}", &w);
    }
    else
    {
        struct dbus_r r = m->body;
        const char *iface = dbus_r_str(&r);
        const char *name = dbus_r_str(&r);

        if (!strcmp(iface, PLAYER_IFACE) &&
            w_value(&w, name, have ? &t : NULL, &s))
            dbus_reply(&conn, m, "v", &w);
        else
            dbus_reply_error(&conn, m, ERR_INVALID_ARGS);
    }
}

static bool has_media_iface(struct dbus_r *r, bool added)
{
    /* InterfacesAdded: o a{sa{sv}}; InterfacesRemoved: o as */
    size_t end;

    dbus_r_str(r);
    end = dbus_r_array(r, added ? "{sa{sv}}" : "s");
    while (r->pos < end)
    {
        const char *rest = "a{sv}";
        const char *name;

        if (added)
            dbus_r_struct(r);
        name = dbus_r_str(r);
        if (!strcmp(name, MEDIA_IFACE))
            return true;
        if (added)
            dbus_r_skip(r, &rest);
    }
    return false;
}

static void handle_signal(const struct dbus_msg *m)
{
    struct dbus_r r = m->body;

    if (!strcmp(m->member, "NameOwnerChanged") && !strcmp(m->iface, BUS))
    {
        const char *name = dbus_r_str(&r);
        const char *owner;

        dbus_r_str(&r);
        owner = dbus_r_str(&r);
        if (!r.err && !strcmp(name, BLUEZ))
        {
            /* bluetoothd went or (re)started, without our player */
            registered = 0;
            if (owner[0])
                try_register();
        }
    }
    else if (!strcmp(m->iface, OM_IFACE) && !strcmp(m->path, "/"))
    {
        bool added = !strcmp(m->member, "InterfacesAdded");

        if ((added || !strcmp(m->member, "InterfacesRemoved")) &&
            has_media_iface(&r, added))
        {
            registered = 0;
            if (added)
                try_register();
        }
    }
}

static void handle(const struct dbus_msg *m)
{
    switch (m->type)
    {
    case DBUS_METHOD_CALL:
        handle_call(m);
        break;

    case DBUS_SIGNAL:
        handle_signal(m);
        break;

    case DBUS_METHOD_RETURN:
    case DBUS_ERROR:
        if (register_serial && m->reply_serial == register_serial)
        {
            register_serial = 0;
            registered = m->type == DBUS_METHOD_RETURN ||
                         !strcmp(m->error, "org.bluez.Error.AlreadyExists");
            DEBUGF("bt-mpris: RegisterPlayer: %s\n",
                   m->type == DBUS_METHOD_RETURN ? "ok" : m->error);
        }
        break;
    }
}

static void *bus_thread(void *arg)
{
    sigset_t set;
    int backoff = 1;

    (void)arg;

    /* SIGIO is for the local PCM device's handler on the main thread */
    sigemptyset(&set);
    sigaddset(&set, SIGIO);
    pthread_sigmask(SIG_BLOCK, &set, NULL);

    for (;;)
    {
        if (dbus_connect(&conn) == 0)
        {
            struct dbus_msg m;

            backoff = 1;
            /* Only what we act on, so the thread sleeps otherwise */
            add_match("type='signal',sender='" BUS "',interface='" BUS "',"
                      "member='NameOwnerChanged',arg0='" BLUEZ "'");
            add_match("type='signal',sender='" BLUEZ "',interface='"
                      OM_IFACE "',member='InterfacesAdded',"
                      "arg0path='" ADAPTER_PATH "'");
            add_match("type='signal',sender='" BLUEZ "',interface='"
                      OM_IFACE "',member='InterfacesRemoved',"
                      "arg0path='" ADAPTER_PATH "'");
            /* Fails if there's no adapter yet; InterfacesAdded then */
            try_register();

            while (dbus_receive(&conn))
                while (dbus_next(&conn, &m))
                    handle(&m);

            registered = 0;
            register_serial = 0;
            dbus_close(&conn);
            DEBUGF("bt-mpris: lost the bus\n");
        }

        sleep(backoff);
        if (backoff < 30)
            backoff *= 2;
    }
    return NULL;
}

void bt_mpris_init(void)
{
    pthread_attr_t attr;
    pthread_t thread;

    pthread_attr_init(&attr);
    pthread_attr_setdetachstate(&attr, PTHREAD_CREATE_DETACHED);
    pthread_attr_setstacksize(&attr, 64 * 1024);
    pthread_create(&thread, &attr, bus_thread, NULL);
    pthread_attr_destroy(&attr);
}
