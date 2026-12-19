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
#include <unistd.h>

#include "debug.h"
#include "bt-bus-hiby.h"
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

static void handle(const struct dbus_msg *m)
{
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
