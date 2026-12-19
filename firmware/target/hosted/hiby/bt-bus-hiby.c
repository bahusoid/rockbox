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

/* The thread only waits on the socket. What it gets is what we asked for
 * with AddMatch and calls to our own objects, so it sleeps otherwise.
 * Sending isn't its business: dbus_send() works from any thread. */

#include "config.h"

#include <pthread.h>
#include <signal.h>
#include <string.h>
#include <unistd.h>

#include "debug.h"
#include "bt-bus-hiby.h"
#include "bt-hiby.h"
#ifdef HAVE_BT_AVRCP_METADATA
#include "bt-avrcp-hiby.h"
#endif

#if defined(HAVE_BT_AVRCP_METADATA) && !defined(HAVE_BT_AVRCP_SYS_SERVER)
#define HAVE_MPRIS
#endif

/* Biggest message taken in: a powered adapter's InterfacesAdded is some
 * 3 KB. Untouched pages of it cost nothing. */
static uint8_t rbuf[64 * 1024];
struct dbus_conn hiby_bt_bus = DBUS_CONN_INIT(rbuf);

#define PROPS_IFACE "org.freedesktop.DBus.Properties"

static void add_match(const char *rule)
{
    uint8_t buf[256];
    struct dbus_w w;

    dbus_w_init(&w, buf, sizeof(buf));
    dbus_w_str(&w, rule);
    dbus_send(&hiby_bt_bus, DBUS_METHOD_CALL, DBUS_NO_REPLY_EXPECTED,
              "org.freedesktop.DBus", "/org/freedesktop/DBus",
              "org.freedesktop.DBus", "AddMatch", NULL, 0, "s", &w);
}

/* bluealsa's PCM changed: the sink's volume when the headset changed it
 * (or as the echo of ours). Nothing else of a PCM changes while playing. */
static bool pcm_changed(const struct dbus_msg *m)
{
    struct dbus_r r = m->body;
    size_t end;

    if (m->type != DBUS_SIGNAL || strcmp(m->iface, PROPS_IFACE) ||
        strcmp(m->member, "PropertiesChanged") ||
        strncmp(m->path, "/org/bluealsa/", 14))
        return false;

    if (strcmp(dbus_r_str(&r), "org.bluealsa.PCM1"))
        return true;

    end = dbus_r_array(&r, "{sv}");
    while (r.pos < end)
    {
        const char *name, *sig;

        dbus_r_struct(&r);
        name = dbus_r_str(&r);
        sig = dbus_r_variant(&r);
        if (!strcmp(name, "Volume") && !strcmp(sig, "q"))
        {
            /* Left in the high byte, its top bit is mute */
            uint16_t v = dbus_r_u16(&r);
            if (!r.err)
                hiby_bt_sink_volume_changed(m->path, (v >> 8) & 0x7f);
            break;
        }
        dbus_r_skip(&r, &sig);
    }
    return true;
}

static void handle(const struct dbus_msg *m)
{
    if (pcm_changed(m))
        return;
#ifdef HAVE_MPRIS
    if (bt_mpris_handle(m))
        return;
#endif
    if (m->type == DBUS_METHOD_CALL)
        dbus_reply_error(&hiby_bt_bus, m,
                         "org.freedesktop.DBus.Error.UnknownObject");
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
        if (dbus_connect(&hiby_bt_bus) == 0)
        {
            struct dbus_msg m;

            backoff = 1;
            add_match("type='signal',sender='org.bluealsa',interface='"
                      PROPS_IFACE "',member='PropertiesChanged',"
                      "arg0='org.bluealsa.PCM1'");
#ifdef HAVE_MPRIS
            bt_mpris_connected();
#endif
            while (dbus_receive(&hiby_bt_bus))
                while (dbus_next(&hiby_bt_bus, &m))
                    handle(&m);

#ifdef HAVE_MPRIS
            bt_mpris_disconnected();
#endif
            dbus_close(&hiby_bt_bus);
            DEBUGF("bt-bus: lost the bus\n");
        }

        sleep(backoff);
        if (backoff < 30)
            backoff *= 2;
    }
    return NULL;
}

void hiby_bt_bus_init(void)
{
    pthread_attr_t attr;
    pthread_t thread;

    pthread_attr_init(&attr);
    pthread_attr_setdetachstate(&attr, PTHREAD_CREATE_DETACHED);
    pthread_attr_setstacksize(&attr, 64 * 1024);
    pthread_create(&thread, &attr, bus_thread, NULL);
    pthread_attr_destroy(&attr);
}
