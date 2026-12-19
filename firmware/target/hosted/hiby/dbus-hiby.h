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

/* A small D-Bus client: the wire protocol itself, for the few messages a
 * Bluetooth media player needs, without libdbus (which isn't in the
 * toolchain). Little-endian messages only, which is all a local bus on
 * this device carries. No file descriptor passing. */

#ifndef DBUS_HIBY_H
#define DBUS_HIBY_H

#include <pthread.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

enum
{
    DBUS_METHOD_CALL   = 1,
    DBUS_METHOD_RETURN = 2,
    DBUS_ERROR         = 3,
    DBUS_SIGNAL        = 4,
};

#define DBUS_NO_REPLY_EXPECTED 0x1

/* Writes a message body (or header) into a caller's buffer. Running out of
 * room sets err and stops writing; check it once at the end. */
struct dbus_w
{
    uint8_t *buf;
    size_t len;
    size_t cap;
    bool err;
};

struct dbus_w_array
{
    size_t len_at;
    size_t start;
};

void dbus_w_init(struct dbus_w *w, void *buf, size_t cap);
void dbus_w_byte(struct dbus_w *w, uint8_t v);
void dbus_w_bool(struct dbus_w *w, bool v);
void dbus_w_u16(struct dbus_w *w, uint16_t v);
void dbus_w_i32(struct dbus_w *w, int32_t v);
void dbus_w_u32(struct dbus_w *w, uint32_t v);
void dbus_w_i64(struct dbus_w *w, int64_t v);
void dbus_w_str(struct dbus_w *w, const char *s);   /* 's' and 'o' */
void dbus_w_sig(struct dbus_w *w, const char *s);   /* 'g' */
/* A struct or dict entry starts on 8 bytes */
void dbus_w_struct(struct dbus_w *w);
/* elem: the element's signature, e.g. "{sv}" or "s" */
void dbus_w_array_begin(struct dbus_w *w, const char *elem,
                        struct dbus_w_array *a);
void dbus_w_array_end(struct dbus_w *w, const struct dbus_w_array *a);
/* An a{sv} entry: the key and the variant's signature, value next */
void dbus_w_entry(struct dbus_w *w, const char *key, const char *sig);

/* Reads a message body. Values point into the message. */
struct dbus_r
{
    const uint8_t *buf;
    size_t pos;
    size_t len;
    bool err;
};

uint8_t dbus_r_byte(struct dbus_r *r);
bool dbus_r_bool(struct dbus_r *r);
uint16_t dbus_r_u16(struct dbus_r *r);
uint32_t dbus_r_u32(struct dbus_r *r);
const char *dbus_r_str(struct dbus_r *r);   /* "" on error */
const char *dbus_r_sig(struct dbus_r *r);
/* Steps into an array: returns where it ends, for "while (r->pos < end)" */
size_t dbus_r_array(struct dbus_r *r, const char *elem);
void dbus_r_struct(struct dbus_r *r);
/* Steps into a variant: returns the signature of what's inside */
const char *dbus_r_variant(struct dbus_r *r);
/* Steps over one value of type *sig, moving *sig past it */
void dbus_r_skip(struct dbus_r *r, const char **sig);

struct dbus_msg
{
    uint8_t type;
    uint8_t flags;
    uint32_t serial;
    uint32_t reply_serial;
    const char *path;
    const char *iface;
    const char *member;
    const char *error;
    const char *sender;
    const char *sig;
    struct dbus_r body;
};

struct dbus_conn
{
    int fd;
    uint32_t serial;
    pthread_mutex_t wlock;  /* sending is fine from any thread */
    uint8_t *rbuf;          /* receiving from one thread only */
    size_t rcap;            /* no message is bigger than this */
    size_t rlen;
    size_t rdone;           /* bytes of rbuf already handed out */
};

#define DBUS_CONN_INIT(buf) \
    { -1, 0, PTHREAD_MUTEX_INITIALIZER, (buf), sizeof(buf), 0, 0 }

/* Connects to the system bus, authenticates and says Hello. 0 on success. */
int dbus_connect(struct dbus_conn *c);
void dbus_close(struct dbus_conn *c);

/* Sends one message; body may be NULL for none. Returns its serial, or 0
 * if it couldn't be sent (the connection is then best closed). */
uint32_t dbus_send(struct dbus_conn *c, int type, int flags,
                   const char *dest, const char *path, const char *iface,
                   const char *member, const char *error,
                   uint32_t reply_serial, const char *sig,
                   const struct dbus_w *body);

/* Replies to a method call, unless it asked for none */
bool dbus_reply(struct dbus_conn *c, const struct dbus_msg *call,
                const char *sig, const struct dbus_w *body);
bool dbus_reply_error(struct dbus_conn *c, const struct dbus_msg *call,
                      const char *name);

/* Takes what the socket has (blocks if nothing). False: connection gone. */
bool dbus_receive(struct dbus_conn *c);
/* The next complete message received, if any. It stays valid until the
 * next dbus_receive(). */
bool dbus_next(struct dbus_conn *c, struct dbus_msg *m);

#endif /* DBUS_HIBY_H */
