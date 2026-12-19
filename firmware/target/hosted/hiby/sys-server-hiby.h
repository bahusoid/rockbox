/***************************************************************************
 *             __________               __   ___.
 *   Open      \______   \ ____   ____ |  | _\_ |__   _______  ___
 *   Source     |       _//  _ \_/ ___\|  |/ /| __ \ /  _ \  \/  /
 *   Jukebox    |    |   (  <_> )  \___|    < | \_\ (  <_> > <  <
 *   Firmware   |____|_  /\____/ \___  >__|_ \|___  /\____/__/\_ \
 *                     \/            \/     \/    \/            \/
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
#ifndef SYS_SERVER_HIBY_H
#define SYS_SERVER_HIBY_H

#include <stddef.h>

/* Client for the stock HiBy daemon /usr/bin/sys_server, which keeps
 * running under Rockbox. It takes one text command per connection on the
 * stream socket /var/run/sys_server and answers with a short reply, "OK"
 * or "<CMD>:OK" / "FAIL". Only built with HAVE_BT_AVRCP_SYS_SERVER, which
 * uses:
 *   BT:METADATA:<title>\t<artist>\t<album>\t<genre>\t<length_ms>
 *   BT:PLAYER_STATUS:playing|paused|stopped
 *   BT:POSITION:<ms>
 * to feed the MPRIS player sys_server registers with BlueZ
 * (/org/bluez/hiby/player), which then answers AVRCP for us. Also known:
 *   BT:ABSVOL:<mac> <0..127>   sets bluealsa's PCM1 Volume of the sink,
 *                              which Rockbox now does itself (bt-hiby.c)
 *
 * Sends the command and waits up to 300 ms for the reply (reply may be
 * NULL). Returns 0 once the reply arrived, -1 on failure. Blocks the
 * calling thread; any thread. */
int hiby_sys_server_command(const char *command, char *reply, size_t reply_size);

#endif /* SYS_SERVER_HIBY_H */
