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
#ifndef BT_HIBY_H
#define BT_HIBY_H

#include <stdbool.h>
#include <stddef.h>
#include <sys/types.h>

/* Bluetooth manager for HiBy targets.
 *
 * A pthread of its own (not a Rockbox thread) owns everything slow about
 * Bluetooth: it follows BlueALSA through "bluealsa-cli monitor", routes
 * audio to an A2DP sink as soon as one appears (whether or not anything is
 * playing), falls back to the local output when it goes away, and runs the
 * bluetoothctl/bluealsa-cli commands the UI asks for. Rockbox threads never
 * wait on it except through hiby_bt_cmd_poll(). */

#define HIBY_BT_MAC_LEN   18
#define HIBY_BT_NAME_LEN  80
#define HIBY_BT_CODEC_LEN 16

struct hiby_bt_route
{
    bool connected;                 /* audio goes to this sink */
    char mac[HIBY_BT_MAC_LEN];      /* last routed device, kept after it goes */
    char name[HIBY_BT_NAME_LEN];
    char codec[HIBY_BT_CODEC_LEN];
};

/* Start the manager. Once, from a Rockbox thread, after audio_init(). */
void hiby_bt_init(void);

/* A process by its name (/proc/<pid>/comm), -1 if none. Any thread. */
pid_t hiby_bt_find_pid(const char *comm);

/* Snapshot of the current route. Any thread. */
void hiby_bt_get_route(struct hiby_bt_route *route);

/* For the button tick: SYS_BT_PLUGGED / SYS_BT_UNPLUGGED (or
 * SYS_BT_VOLUME, SYS_BT_PLAYER_SETTINGS) to post, or 0. */
long hiby_bt_take_event(void);

/* Absolute volume for the sink audio goes to, 0..127 (AVRCP's scale).
 * Any thread, never blocks: the manager sends it if it's a change. */
void hiby_bt_set_volume(int volume);
/* From the bus thread: bluealsa's PCM at pcm_path has this volume now.
 * If it's the routed sink and not our own doing, the headset changed it:
 * SYS_BT_VOLUME goes to the UI. */
void hiby_bt_sink_volume_changed(const char *pcm_path, int volume);
/* On the UI thread: the volume (0..127) the headset set, false if none */
bool hiby_bt_take_volume(int *volume);
/* Rockbox follows the headset with this, as close as it gets: no need to
 * send it */
void hiby_bt_volume_followed(int volume);
/* Rockbox's volume (SOUND_VOLUME units) as the sink's 0..127, the way
 * it's sent (hibylinux_codec.c) */
int hiby_bt_volume_step(int volume);

/* From the PCM layer (any pthread): the Bluetooth output failed and
 * playback already moved to the local device. */
void hiby_bt_notify_output_lost(void);

enum hiby_bt_cmd_id
{
    HIBY_BT_CMD_CONNECT,      /* mac, name, pair */
    HIBY_BT_CMD_DISCONNECT,
    HIBY_BT_CMD_SET_CODEC,    /* codec */
    HIBY_BT_CMD_ROUTE_LOCAL,  /* e.g. before turning Bluetooth off */
    HIBY_BT_CMD_RUN,          /* fn(arg) on the manager thread */
    HIBY_BT_CMD_RX_START,     /* receiver mode on, see bt-rx-hiby.h */
    HIBY_BT_CMD_RX_STOP,      /* and off again */
};

enum hiby_bt_status
{
    HIBY_BT_OK = 0,
    HIBY_BT_ERR_BUSY,
    HIBY_BT_ERR_UNAVAILABLE,
    HIBY_BT_ERR_PAIR,
    HIBY_BT_ERR_CONNECT,
    HIBY_BT_ERR_ROUTE,
    HIBY_BT_ERR_CODEC,
};

struct hiby_bt_cmd
{
    enum hiby_bt_cmd_id id;
    char mac[HIBY_BT_MAC_LEN];
    char name[HIBY_BT_NAME_LEN];
    char codec[HIBY_BT_CODEC_LEN];
    bool pair;
    /* HIBY_BT_CMD_RUN: runs on a pthread, so no Rockbox kernel calls
     * (sleep, splash, queues...) in there. Returns the command status. */
    int (*fn)(void *arg);
    void *arg;
};

/* Queue a command for the manager thread. False if one is still running
 * or the manager isn't up. */
bool hiby_bt_cmd_start(const struct hiby_bt_cmd *cmd);
/* True once the command finished, with its hiby_bt_status in *result. */
bool hiby_bt_cmd_poll(int *result);

/* Run a shell command, capture its stdout (NUL terminated, may be NULL),
 * kill it after timeout_ms. Returns its exit status, or -1 on failure or
 * timeout. Blocks the calling thread; any thread. */
int hiby_bt_exec(const char *cmd, char *out, size_t out_len, int timeout_ms);

/* Start a long running helper (argv[0] from PATH) with its stdout on a
 * non-blocking pipe, returned in *out_fd. It gets SIGTERM if we die.
 * Returns its pid, or -1. hiby_bt_kill() ends it and closes the pipe. */
pid_t hiby_bt_spawn(char *const argv[], int *out_fd);
void hiby_bt_kill(pid_t pid, int fd);

/* Wake the manager thread. Any thread, also from a signal handler. */
void hiby_bt_wake(void);

#ifdef HAVE_BT_AVRCP_METADATA
/* Track info for AVRCP (bt-avrcp-hiby.c). Init from hiby_bt_init(); the
 * rest on the manager thread: send what changed while a sink is
 * connected, and the time in ms until it wants to run again (-1: no
 * need). */
void hiby_bt_avrcp_init(void);
void hiby_bt_avrcp_work(bool connected);
int hiby_bt_avrcp_timeout(void);
/* Once per request from a remote (SYS_BT_PLAYER_SETTINGS), any thread */
bool hiby_bt_avrcp_take_post(void);
/* What the remote asked for, on the UI thread: repeat (REPEAT_*) and
 * shuffle (0/1), -1 for either it didn't ask to change. False if none. */
bool hiby_bt_avrcp_take_request(int *repeat, int *shuffle);
#endif

#endif /* BT_HIBY_H */
