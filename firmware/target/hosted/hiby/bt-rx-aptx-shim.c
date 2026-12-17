/***************************************************************************
 *             __________               __   ___.
 *   Open      \______   \ ____   ____ |  | _\_ |__   _______  ___
 *   Source     |       _//  _ \_/ ___\|  |/ /| __ \ /  _ \  \/  /
 *   Jukebox    |    |   (  <_> )  \___|    < | \_\ (  <_> > <  <
 *   Firmware   |____|_  /\____/ \___  >__|_ \|___  /\____/__/\_ \
 *                     \/            \/     \/    \/            \/
 * $Id$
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

/* LD_PRELOAD shim for the device's BlueALSA (v4.1.1) in receiver mode, not
 * part of Rockbox itself: built as a shared object, embedded in the binary
 * and preloaded into bluealsa only while receiver mode runs.
 *
 * Plain aptX has no framing: it's a stream of 4 byte words, which a sender
 * may cut into packets anywhere. Android does: its 44.1 kHz aptX packets
 * are 660 or 672 bytes, and with the default L2CAP MTU (672, minus its own
 * overhead) the 672 byte ones go out as 663 + 9. BlueALSA decodes each
 * packet on its own, 4 bytes at a time, and drops whatever's left: the
 * stream slips by 3 bytes, the decoder loses sync, and ~9% of the audio
 * goes missing. Speakers take aptX as the stream it is.
 *
 * So for the aptX decoder thread (by its name) reading its Bluetooth socket
 * (a seqpacket one), keep the trailing partial word and put it in front of
 * the next packet. BlueALSA then only ever sees whole words. */

#include <errno.h>
#include <string.h>
#include <unistd.h>
#include <sys/prctl.h>
#include <sys/socket.h>

extern ssize_t __read(int fd, void *buf, size_t count);

#define APTX_WORD 4

static __thread unsigned char carry[APTX_WORD];
static __thread size_t carry_len;
static __thread int carry_fd = -1;

static int is_aptx_bt(int fd)
{
    char name[16 + 1];
    int type;
    socklen_t len = sizeof(type);

    if (prctl(PR_GET_NAME, name, 0, 0, 0) != 0)
        return 0;
    name[16] = '\0';
    if (strcmp(name, "ba-a2dp-aptx"))   /* not "ba-a2dp-aptx-hd" either */
        return 0;
    if (getsockopt(fd, SOL_SOCKET, SO_TYPE, &type, &len) != 0)
        return 0;                       /* e.g. the thread's control pipe */
    return type == SOCK_SEQPACKET;
}

ssize_t read(int fd, void *buf, size_t count)
{
    unsigned char *p = buf;
    size_t have, keep;
    ssize_t n;
    int saved;

    if (!is_aptx_bt(fd))
        return __read(fd, buf, count);

    if (fd != carry_fd)
    {
        carry_fd = fd;
        carry_len = 0;
    }
    if (count <= carry_len + APTX_WORD)
        return __read(fd, buf, count);

    n = __read(fd, p + carry_len, count - carry_len);
    if (n <= 0)
    {
        saved = errno;
        if (n == 0)
            carry_len = 0;      /* closed */
        errno = saved;
        return n;
    }

    memcpy(p, carry, carry_len);
    have = carry_len + (size_t)n;
    keep = have % APTX_WORD;
    if (have == keep)
    {
        /* Not even a word (no sender does that). Can't hold it back:
         * nothing read means an error or the end to BlueALSA. Hand it
         * over, it drops it as it always has. */
        carry_len = 0;
        return (ssize_t)have;
    }
    memcpy(carry, p + have - keep, keep);
    carry_len = keep;
    return (ssize_t)(have - keep);
}
