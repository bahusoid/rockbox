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

/* Written from the D-Bus specification ("Message Protocol"): a 16 byte
 * fixed header, the header fields as a(yv), padding to 8, then the body.
 * Every value sits on its natural alignment, counted from the start of the
 * message. */

#include <errno.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <sys/uio.h>
#include <sys/un.h>

#include "dbus-hiby.h"

#define BUS_SOCKET "/var/run/dbus/system_bus_socket"

static size_t type_align(char t)
{
    switch (t)
    {
    case 'n': case 'q':
        return 2;
    case 'b': case 'i': case 'u': case 'h': case 's': case 'o': case 'a':
        return 4;
    case 'x': case 't': case 'd': case '(': case '{':
        return 8;
    default:    /* y g v */
        return 1;
    }
}

/* ---- writing ---- */

void dbus_w_init(struct dbus_w *w, void *buf, size_t cap)
{
    w->buf = buf;
    w->len = 0;
    w->cap = cap;
    w->err = false;
}

static void w_put(struct dbus_w *w, const void *p, size_t n)
{
    if (w->err || w->len + n > w->cap)
    {
        w->err = true;
        return;
    }
    memcpy(w->buf + w->len, p, n);
    w->len += n;
}

static void w_align(struct dbus_w *w, size_t n)
{
    static const uint8_t zero[8];
    size_t pad = (n - (w->len & (n - 1))) & (n - 1);

    w_put(w, zero, pad);
}

void dbus_w_byte(struct dbus_w *w, uint8_t v)
{
    w_put(w, &v, 1);
}

void dbus_w_u16(struct dbus_w *w, uint16_t v)
{
    w_align(w, 2);
    w_put(w, &v, 2);
}

void dbus_w_u32(struct dbus_w *w, uint32_t v)
{
    w_align(w, 4);
    w_put(w, &v, 4);    /* host order is the message's: little-endian */
}

void dbus_w_i32(struct dbus_w *w, int32_t v)
{
    dbus_w_u32(w, (uint32_t)v);
}

void dbus_w_bool(struct dbus_w *w, bool v)
{
    dbus_w_u32(w, v ? 1 : 0);
}

void dbus_w_i64(struct dbus_w *w, int64_t v)
{
    w_align(w, 8);
    w_put(w, &v, 8);
}

void dbus_w_str(struct dbus_w *w, const char *s)
{
    size_t n = strlen(s);

    dbus_w_u32(w, n);
    w_put(w, s, n + 1);
}

void dbus_w_sig(struct dbus_w *w, const char *s)
{
    size_t n = strlen(s);

    dbus_w_byte(w, n);
    w_put(w, s, n + 1);
}

void dbus_w_struct(struct dbus_w *w)
{
    w_align(w, 8);
}

void dbus_w_array_begin(struct dbus_w *w, const char *elem,
                        struct dbus_w_array *a)
{
    dbus_w_u32(w, 0);   /* the length, filled in at the end */
    a->len_at = w->len - 4;
    /* The padding to the first element is there even with no elements,
     * and isn't part of the length */
    w_align(w, type_align(elem[0]));
    a->start = w->len;
}

void dbus_w_array_end(struct dbus_w *w, const struct dbus_w_array *a)
{
    uint32_t n = w->len - a->start;

    if (!w->err)
        memcpy(w->buf + a->len_at, &n, 4);
}

void dbus_w_entry(struct dbus_w *w, const char *key, const char *sig)
{
    dbus_w_struct(w);
    dbus_w_str(w, key);
    dbus_w_sig(w, sig);
}

/* ---- reading ---- */

static void r_fail(struct dbus_r *r)
{
    r->err = true;
    r->pos = r->len;    /* ends every "while (pos < end)" */
}

static bool r_align(struct dbus_r *r, size_t n)
{
    size_t pos = (r->pos + n - 1) & ~(n - 1);

    if (r->err || pos > r->len)
    {
        r_fail(r);
        return false;
    }
    r->pos = pos;
    return true;
}

static bool r_take(struct dbus_r *r, void *dst, size_t n)
{
    if (r->err || r->pos + n > r->len)
    {
        r_fail(r);
        return false;
    }
    if (dst)
        memcpy(dst, r->buf + r->pos, n);
    r->pos += n;
    return true;
}

uint8_t dbus_r_byte(struct dbus_r *r)
{
    uint8_t v = 0;

    r_take(r, &v, 1);
    return v;
}

uint16_t dbus_r_u16(struct dbus_r *r)
{
    uint16_t v = 0;

    if (r_align(r, 2))
        r_take(r, &v, 2);
    return v;
}

uint32_t dbus_r_u32(struct dbus_r *r)
{
    uint32_t v = 0;

    if (r_align(r, 4))
        r_take(r, &v, 4);
    return v;
}

bool dbus_r_bool(struct dbus_r *r)
{
    return dbus_r_u32(r) != 0;
}

static const char *r_text(struct dbus_r *r, size_t n)
{
    const char *s;

    if (r->err || r->pos + n + 1 > r->len || r->buf[r->pos + n] != '\0')
    {
        r_fail(r);
        return "";
    }
    s = (const char *)r->buf + r->pos;
    r->pos += n + 1;
    return s;
}

const char *dbus_r_str(struct dbus_r *r)
{
    uint32_t n = dbus_r_u32(r);

    return r_text(r, n);
}

const char *dbus_r_sig(struct dbus_r *r)
{
    uint8_t n = dbus_r_byte(r);

    return r_text(r, n);
}

size_t dbus_r_array(struct dbus_r *r, const char *elem)
{
    uint32_t n = dbus_r_u32(r);

    if (!r_align(r, type_align(elem[0])) || r->pos + n > r->len)
    {
        r_fail(r);
        return r->pos;
    }
    return r->pos + n;
}

void dbus_r_struct(struct dbus_r *r)
{
    r_align(r, 8);
}

const char *dbus_r_variant(struct dbus_r *r)
{
    return dbus_r_sig(r);
}

/* Past one complete type in a signature */
static const char *sig_next(const char *s)
{
    char close;

    switch (*s)
    {
    case '\0':
        return s;
    case 'a':
        return sig_next(s + 1);
    case '(':
    case '{':
        close = *s == '(' ? ')' : '}';
        s++;
        while (*s && *s != close)
            s = sig_next(s);
        return *s ? s + 1 : s;
    default:
        return s + 1;
    }
}

void dbus_r_skip(struct dbus_r *r, const char **sig)
{
    const char *s = *sig;
    char t = *s;

    if (r->err || !t)
    {
        r_fail(r);
        return;
    }

    switch (t)
    {
    case 'y':
        r_take(r, NULL, 1);
        break;
    case 'n': case 'q':
        if (r_align(r, 2))
            r_take(r, NULL, 2);
        break;
    case 'b': case 'i': case 'u': case 'h':
        dbus_r_u32(r);
        break;
    case 'x': case 't': case 'd':
        if (r_align(r, 8))
            r_take(r, NULL, 8);
        break;
    case 's': case 'o':
        dbus_r_str(r);
        break;
    case 'g':
        dbus_r_sig(r);
        break;
    case 'v':
    {
        const char *inner = dbus_r_variant(r);
        dbus_r_skip(r, &inner);
        break;
    }
    case 'a':
    {
        /* The length says where it ends: no need to look inside */
        size_t end = dbus_r_array(r, s + 1);
        r->pos = end;
        break;
    }
    case '(':
    case '{':
    {
        const char close = t == '(' ? ')' : '}';
        const char *p = s + 1;

        dbus_r_struct(r);
        while (*p && *p != close && !r->err)
            dbus_r_skip(r, &p);
        break;
    }
    default:
        r_fail(r);
        break;
    }

    *sig = sig_next(s);
}

/* ---- sending ---- */

static void h_field(struct dbus_w *h, uint8_t code, const char *sig,
                    const char *s, uint32_t u)
{
    dbus_w_struct(h);
    dbus_w_byte(h, code);
    dbus_w_sig(h, sig);
    if (sig[0] == 'u')
        dbus_w_u32(h, u);
    else if (sig[0] == 'g')
        dbus_w_sig(h, s);
    else
        dbus_w_str(h, s);
}

static bool send_all(int fd, struct iovec *iov, int cnt)
{
    while (cnt > 0)
    {
        struct msghdr mh;
        ssize_t n;

        memset(&mh, 0, sizeof(mh));
        mh.msg_iov = iov;
        mh.msg_iovlen = cnt;
        n = sendmsg(fd, &mh, MSG_NOSIGNAL);
        if (n < 0)
        {
            if (errno == EINTR)
                continue;
            return false;
        }

        while (cnt > 0 && (size_t)n >= iov->iov_len)
        {
            n -= iov->iov_len;
            iov++;
            cnt--;
        }
        if (cnt > 0)
        {
            iov->iov_base = (char *)iov->iov_base + n;
            iov->iov_len -= n;
        }
    }
    return true;
}

uint32_t dbus_send(struct dbus_conn *c, int type, int flags,
                   const char *dest, const char *path, const char *iface,
                   const char *member, const char *error,
                   uint32_t reply_serial, const char *sig,
                   const struct dbus_w *body)
{
    uint8_t hbuf[512];
    struct dbus_w h;
    struct dbus_w_array fields;
    struct iovec iov[2];
    uint32_t serial = 0;
    size_t body_len = body ? body->len : 0;

    if (body && body->err)
        return 0;

    pthread_mutex_lock(&c->wlock);
    if (c->fd < 0)
        goto out;

    serial = ++c->serial;
    if (!serial)
        serial = ++c->serial;

    dbus_w_init(&h, hbuf, sizeof(hbuf));
    dbus_w_byte(&h, 'l');
    dbus_w_byte(&h, type);
    dbus_w_byte(&h, flags);
    dbus_w_byte(&h, 1);
    dbus_w_u32(&h, body_len);
    dbus_w_u32(&h, serial);

    dbus_w_array_begin(&h, "(yv)", &fields);
    if (path)
        h_field(&h, 1, "o", path, 0);
    if (iface)
        h_field(&h, 2, "s", iface, 0);
    if (member)
        h_field(&h, 3, "s", member, 0);
    if (error)
        h_field(&h, 4, "s", error, 0);
    if (reply_serial)
        h_field(&h, 5, "u", NULL, reply_serial);
    if (dest)
        h_field(&h, 6, "s", dest, 0);
    if (sig && sig[0] && body_len)
        h_field(&h, 8, "g", sig, 0);
    dbus_w_array_end(&h, &fields);
    w_align(&h, 8);

    if (h.err)
    {
        serial = 0;
        goto out;
    }

    iov[0].iov_base = hbuf;
    iov[0].iov_len = h.len;
    iov[1].iov_base = body_len ? body->buf : NULL;
    iov[1].iov_len = body_len;

    if (!send_all(c->fd, iov, body_len ? 2 : 1))
    {
        /* Half a message on the wire: the stream is unusable now. The
         * reader sees the connection go and starts over. */
        shutdown(c->fd, SHUT_RDWR);
        serial = 0;
    }

out:
    pthread_mutex_unlock(&c->wlock);
    return serial;
}

bool dbus_reply(struct dbus_conn *c, const struct dbus_msg *call,
                const char *sig, const struct dbus_w *body)
{
    if (call->flags & DBUS_NO_REPLY_EXPECTED)
        return true;
    return dbus_send(c, DBUS_METHOD_RETURN, 0, call->sender, NULL, NULL,
                     NULL, NULL, call->serial, sig, body) != 0;
}

bool dbus_reply_error(struct dbus_conn *c, const struct dbus_msg *call,
                      const char *name)
{
    if (call->flags & DBUS_NO_REPLY_EXPECTED)
        return true;
    return dbus_send(c, DBUS_ERROR, 0, call->sender, NULL, NULL, NULL,
                     name, call->serial, NULL, NULL) != 0;
}

/* ---- receiving ---- */

bool dbus_receive(struct dbus_conn *c)
{
    ssize_t n;

    if (c->rdone)
    {
        memmove(c->rbuf, c->rbuf + c->rdone, c->rlen - c->rdone);
        c->rlen -= c->rdone;
        c->rdone = 0;
    }

    if (c->rlen >= c->rcap)
        return false;   /* a message too big for us: start over */

    do
        n = read(c->fd, c->rbuf + c->rlen, c->rcap - c->rlen);
    while (n < 0 && errno == EINTR);

    if (n <= 0)
        return false;

    c->rlen += n;
    return true;
}

bool dbus_next(struct dbus_conn *c, struct dbus_msg *m)
{
    const uint8_t *p = c->rbuf + c->rdone;
    size_t avail = c->rlen - c->rdone;
    uint32_t body_len, fields_len;
    size_t head, total;
    struct dbus_r r;

    if (avail < 16)
        return false;

    if (p[0] != 'l' || p[3] != 1)
    {
        /* Not something this client speaks: drop the connection */
        shutdown(c->fd, SHUT_RDWR);
        c->rdone = c->rlen;
        return false;
    }

    memcpy(&body_len, p + 4, 4);
    memcpy(&fields_len, p + 12, 4);
    head = (16 + (size_t)fields_len + 7) & ~(size_t)7;
    total = head + body_len;

    if (fields_len > c->rcap || body_len > c->rcap || total > c->rcap)
    {
        shutdown(c->fd, SHUT_RDWR);
        c->rdone = c->rlen;
        return false;
    }
    if (avail < total)
        return false;

    memset(m, 0, sizeof(*m));
    m->type = p[1];
    m->flags = p[2];
    memcpy(&m->serial, p + 8, 4);
    m->path = m->iface = m->member = m->error = m->sender = m->sig = "";

    r.buf = p;
    r.pos = 16;
    r.len = 16 + fields_len;
    r.err = false;
    while (r.pos < r.len)
    {
        uint8_t code;
        const char *vs;

        dbus_r_struct(&r);
        code = dbus_r_byte(&r);
        vs = dbus_r_variant(&r);

        if (code == 5 && vs[0] == 'u' && !vs[1])
            m->reply_serial = dbus_r_u32(&r);
        else if (code == 8 && vs[0] == 'g' && !vs[1])
            m->sig = dbus_r_sig(&r);
        else if (code >= 1 && code <= 7 && (vs[0] == 's' || vs[0] == 'o')
                 && !vs[1])
        {
            const char *s = dbus_r_str(&r);
            switch (code)
            {
            case 1: m->path = s; break;
            case 2: m->iface = s; break;
            case 3: m->member = s; break;
            case 4: m->error = s; break;
            case 7: m->sender = s; break;
            default: break;     /* 6: the destination, which is us */
            }
        }
        else
            dbus_r_skip(&r, &vs);
    }

    m->body.buf = p + head;
    m->body.pos = 0;
    m->body.len = body_len;
    m->body.err = false;

    c->rdone += total;
    if (r.err)
        m->type = 0;    /* skipped, the stream goes on */
    return true;
}

/* ---- connecting ---- */

static void set_timeout(int fd, int opt, int ms)
{
    struct timeval tv = { ms / 1000, (ms % 1000) * 1000 };

    setsockopt(fd, SOL_SOCKET, opt, &tv, sizeof(tv));
}

static bool auth_line(int fd, char *line, size_t size)
{
    size_t n = 0;

    while (n + 1 < size)
    {
        ssize_t r = read(fd, line + n, 1);
        if (r < 0 && errno == EINTR)
            continue;
        if (r <= 0)
            return false;
        if (line[n] == '\n' && n > 0 && line[n - 1] == '\r')
        {
            line[n - 1] = '\0';
            return true;
        }
        n++;
    }
    return false;
}

static bool auth_send(int fd, const char *s, size_t n)
{
    struct iovec iov = { (void *)s, n };

    return send_all(fd, &iov, 1);
}

int dbus_connect(struct dbus_conn *c)
{
    struct sockaddr_un addr;
    char uid[16], line[256];
    int fd, n;
    uint32_t hello;

    fd = socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0);
    if (fd < 0)
        return -1;

    memset(&addr, 0, sizeof(addr));
    addr.sun_family = AF_UNIX;
    strcpy(addr.sun_path, BUS_SOCKET);
    if (connect(fd, (struct sockaddr *)&addr, sizeof(addr)) < 0)
        goto fail;

    set_timeout(fd, SO_RCVTIMEO, 2000);
    set_timeout(fd, SO_SNDTIMEO, 1000);

    /* SASL EXTERNAL: the bus checks our uid on the socket, we only name
     * it, as hex digits of its decimal form */
    snprintf(uid, sizeof(uid), "%u", (unsigned)getuid());
    n = snprintf(line, sizeof(line), "AUTH EXTERNAL ");
    for (const char *u = uid; *u; u++)
        n += snprintf(line + n, sizeof(line) - n, "%02x", (unsigned char)*u);
    n += snprintf(line + n, sizeof(line) - n, "\r\n");

    if (!auth_send(fd, "", 1) || !auth_send(fd, line, n) ||
        !auth_line(fd, line, sizeof(line)) || strncmp(line, "OK ", 3) ||
        !auth_send(fd, "BEGIN\r\n", 7))
        goto fail;

    pthread_mutex_lock(&c->wlock);
    c->fd = fd;
    c->serial = 0;
    pthread_mutex_unlock(&c->wlock);
    c->rlen = c->rdone = 0;

    hello = dbus_send(c, DBUS_METHOD_CALL, 0, "org.freedesktop.DBus",
                      "/org/freedesktop/DBus", "org.freedesktop.DBus",
                      "Hello", NULL, 0, NULL, NULL);
    while (hello)
    {
        struct dbus_msg m;

        if (!dbus_receive(c))
            break;
        while (dbus_next(c, &m))
        {
            if (m.reply_serial == hello &&
                (m.type == DBUS_METHOD_RETURN || m.type == DBUS_ERROR))
            {
                if (m.type != DBUS_METHOD_RETURN)
                    goto fail_conn;
                /* From here on the reader waits as long as it takes */
                set_timeout(fd, SO_RCVTIMEO, 0);
                return 0;
            }
        }
    }

fail_conn:
    dbus_close(c);
    return -1;

fail:
    close(fd);
    return -1;
}

void dbus_close(struct dbus_conn *c)
{
    pthread_mutex_lock(&c->wlock);
    if (c->fd >= 0)
        close(c->fd);
    c->fd = -1;
    pthread_mutex_unlock(&c->wlock);
    c->rlen = c->rdone = 0;
}
