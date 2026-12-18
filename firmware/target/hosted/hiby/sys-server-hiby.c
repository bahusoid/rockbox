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
#include <stdio.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <sys/un.h>
#include <unistd.h>

#include "sys-server-hiby.h"

#define HIBY_SYS_SERVER_SOCKET "/var/run/sys_server"

int hiby_sys_server_command(const char *command, char *reply, size_t reply_size)
{
    struct sockaddr_un addr;
    struct timeval tv = { .tv_sec = 0, .tv_usec = 300000 };
    char drain[64];
    int fd = -1;
    int rc = -1;
    ssize_t n;

    if (reply && reply_size > 0)
        reply[0] = '\0';

    if (!command || !*command)
        return -1;

    fd = socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0);
    if (fd < 0)
        return -1;

    setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));

    memset(&addr, 0, sizeof(addr));
    addr.sun_family = AF_UNIX;
    snprintf(addr.sun_path, sizeof(addr.sun_path), "%s", HIBY_SYS_SERVER_SOCKET);

    if (connect(fd, (struct sockaddr *)&addr, sizeof(addr)) < 0)
        goto out;
    if (send(fd, command, strlen(command), MSG_NOSIGNAL) < 0)
        goto out;

    /* Always read the reply, so the daemon's write can't fail on us */
    if (!reply || reply_size < 2)
    {
        reply = drain;
        reply_size = sizeof(drain);
    }

    n = recv(fd, reply, reply_size - 1, 0);
    if (n < 0)
        goto out;
    reply[n] = '\0';

    rc = 0;

out:
    close(fd);
    return rc;
}
