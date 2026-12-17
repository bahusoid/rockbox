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
#ifndef BT_RX_HIBY_H
#define BT_RX_HIBY_H

#include <stdbool.h>
#include "bt-hiby.h"

/* Bluetooth receiver: the player as an A2DP sink (a Bluetooth speaker for
 * a PC or phone), heard through the local output.
 *
 * Nothing of it exists until the UI starts it with HIBY_BT_CMD_RX_START:
 * then BlueALSA is restarted with the a2dp-sink profile, the adapter made
 * discoverable, and a "dbus-monitor" child follows the sender's AVRCP
 * player. A pump pthread reads the sender's audio while its PCM is there.
 * HIBY_BT_CMD_RX_STOP undoes all of it. */

#define HIBY_BT_RX_TEXT_LEN 128

enum hiby_bt_rx_play_status
{
    HIBY_BT_RX_UNKNOWN = 0,   /* no AVRCP player (yet) */
    HIBY_BT_RX_STOPPED,
    HIBY_BT_RX_PLAYING,
    HIBY_BT_RX_PAUSED,
    HIBY_BT_RX_SEEKING,
};

struct hiby_bt_rx_info
{
    bool active;                    /* receiver mode is up */
    bool connected;                 /* a sender's audio stream exists */
    bool streaming;                 /* and audio arrived lately */
    bool has_player;                /* the sender reports what it plays */
    char mac[HIBY_BT_MAC_LEN];      /* sender */
    char name[HIBY_BT_NAME_LEN];
    char local_name[HIBY_BT_NAME_LEN]; /* ours, as the sender lists it */
    char codec[HIBY_BT_CODEC_LEN];
    unsigned int rate;              /* Hz, 0 unknown */
    int volume;                     /* sender's volume, 0..127, -1 unknown */
    enum hiby_bt_rx_play_status status;
    char title[HIBY_BT_RX_TEXT_LEN];
    char artist[HIBY_BT_RX_TEXT_LEN];
    char album[HIBY_BT_RX_TEXT_LEN];
    unsigned long duration_ms;      /* 0 unknown */
    unsigned long position_ms;      /* as reported at position_tick */
    long position_tick;
};

enum hiby_bt_rx_ctl
{
    HIBY_BT_RX_CTL_PLAY_PAUSE,
    HIBY_BT_RX_CTL_NEXT,
    HIBY_BT_RX_CTL_PREV,
    HIBY_BT_RX_CTL_FFWD,
    HIBY_BT_RX_CTL_REWIND,
    HIBY_BT_RX_CTL_STOP_SEEK,
};

/* ---- UI side (Rockbox threads, never block) ---- */

/* Bumped whenever anything hiby_bt_rx_get_info() reports changes */
unsigned int hiby_bt_rx_generation(void);
void hiby_bt_rx_get_info(struct hiby_bt_rx_info *info);
/* Sent to the sender in the background; dropped if it can't be */
void hiby_bt_rx_control(enum hiby_bt_rx_ctl ctl);
/* Call every few ticks while the receiver runs: starts the mixer channel
 * once the sender's audio arrives, at its rate. The channel stops by
 * itself when the sender goes quiet, so the output can sleep. */
void hiby_bt_rx_audio_service(void);
/* Stop the mixer channel, before HIBY_BT_CMD_RX_STOP */
void hiby_bt_rx_audio_stop(void);

/* ---- Bluetooth manager thread only (bt-hiby.c) ---- */

int  bt_rx_mgr_start(void);     /* returns a hiby_bt_status */
void bt_rx_mgr_stop(void);
bool bt_rx_mgr_active(void);
/* A sender's PCM ("/a2dpsnk/source") came or went */
void bt_rx_mgr_pcm_added(const char *mac);
void bt_rx_mgr_pcm_removed(const char *mac);
/* BlueALSA (re)started: the PCMs it serves now */
void bt_rx_mgr_sync_pcms(char macs[][HIBY_BT_MAC_LEN], int count);
/* For the manager's poll(): an fd to watch (or -1), what to do when it
 * is readable, deferred work and when it is due (ms, -1 none) */
int  bt_rx_mgr_fd(void);
void bt_rx_mgr_read(void);
void bt_rx_mgr_work(void);
int  bt_rx_mgr_timeout(void);

/* From bt-hiby.c, for bt-rx-hiby.c */
void hiby_bt_wake(void);

#endif /* BT_RX_HIBY_H */
