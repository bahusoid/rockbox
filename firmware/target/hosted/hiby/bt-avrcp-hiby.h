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

/* Between what's playing (bt-avrcp-hiby.c) and whoever tells BlueZ about it
 * (our own MPRIS player in bt-mpris-hiby.c, or the stock sys_server) */

#ifndef BT_AVRCP_HIBY_H
#define BT_AVRCP_HIBY_H

#include <stdbool.h>

#ifdef HAVE_BT_AVRCP_SYS_SERVER
/* sys_server keeps title, artist and album in 128 bytes */
#define BT_AVRCP_TEXT_LEN   128
#else
#define BT_AVRCP_TEXT_LEN   256
#endif
#define BT_AVRCP_GENRE_LEN  64

struct bt_avrcp_track
{
    char title[BT_AVRCP_TEXT_LEN];
    char artist[BT_AVRCP_TEXT_LEN];
    char album[BT_AVRCP_TEXT_LEN];
    char genre[BT_AVRCP_GENRE_LEN];
    unsigned long length;       /* ms, 0 if unknown */
    int tracknum;               /* 0 if unknown */
};

struct bt_avrcp_state
{
    int status;                 /* AUDIO_STATUS_PLAY / _PAUSE bits */
    int seeking;                /* just jumped forward (1) or back (-1) */
    unsigned long elapsed;      /* ms, 0 when stopped */
    int repeat;                 /* REPEAT_* */
    bool shuffle;
};

enum
{
    BT_AVRCP_META     = 1,
    BT_AVRCP_STATUS   = 2,
    BT_AVRCP_POS      = 4,
    BT_AVRCP_SETTINGS = 8,      /* repeat and shuffle */
    BT_AVRCP_ALL      = 15,
};

/* bt-avrcp-hiby.c, any thread. False (and no track) before the first one
 * started playing. */
bool bt_avrcp_snapshot(struct bt_avrcp_track *track,
                       struct bt_avrcp_state *state);
/* The remote asked for repeat (REPEAT_*) and/or shuffle (0/1), -1 for
 * either it didn't ask to change */
void bt_avrcp_request(int repeat, int shuffle);

#ifndef HAVE_BT_AVRCP_SYS_SERVER
struct dbus_msg;
/* bt-mpris-hiby.c. From the bus thread (bt-bus-hiby.c): it's connected,
 * a message came (false: not for us), it's gone. */
void bt_mpris_connected(void);
bool bt_mpris_handle(const struct dbus_msg *m);
void bt_mpris_disconnected(void);
/* Manager thread. track is NULL if there's none. False if it couldn't be
 * sent (nothing to send while BlueZ doesn't have our player is fine). */
bool bt_mpris_send(int what, const struct bt_avrcp_track *track,
                   const struct bt_avrcp_state *state);
#endif

#endif /* BT_AVRCP_HIBY_H */
