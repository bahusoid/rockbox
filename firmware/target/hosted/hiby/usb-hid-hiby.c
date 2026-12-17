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

/* USB HID for the HiBy gadget targets.
 *
 * The vendor kernel has the f_hid gadget function built in (the stock
 * firmware adds a consumer-control "hid.usb0" next to its USB DAC). Linked
 * into the configfs gadget it does all the USB work itself: descriptors,
 * control requests and the interrupt endpoint. Bound, it shows up as
 * /dev/hidg0, and each write() to it is one input report.
 *
 * What is left here is the report side of firmware/usbstack/usb_hid.c, which
 * the native targets use: the same report IDs and report layouts for the
 * keyboard and consumer-control reports, so usb_hid_send() takes the same
 * ids (apps/usb_keymaps.c, the remote_control plugin). Not carried over: the
 * mouse (HAVE_USB_HID_MOUSE) and the battery feature report, which the
 * kernel would answer with zeros, and which a host would show as an empty
 * battery.
 */

#include <errno.h>
#include <fcntl.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

#include "config.h"
#include "kernel.h"
#include "sysfs.h"
#include "usbstack/usb_hid_usage_tables.h"
#include "usb-hiby-gadget.h"
#include "usb-hid-hiby.h"

/*#define LOGF_ENABLE*/
#include "logf.h"

#define HID_FUNC        USB_GADGET_PATH "/functions/hid.usb0"
#define HID_FUNC_LINK   USB_GADGET_PATH "/configs/c.1/hid.usb0"
#define HID_DEV         "/dev/hidg0"

enum
{
    REPORT_ID_KEYBOARD = 1,
    REPORT_ID_CONSUMER = 2,
};

#define KEYBOARD_KEYS   6
#define LEN_KEYBOARD    (1 + 1 + KEYBOARD_KEYS) /* id, modifiers, keys */
#define LEN_CONSUMER    (1 + 2)                 /* id, 16-bit usage */
#define REPORT_LENGTH   LEN_KEYBOARD            /* the longest report */

static const unsigned char report_desc[] =
{
    /* Keyboard: 8 modifier bits and 6 key slots */
    0x05, 0x01,             /* Usage Page (Generic Desktop) */
    0x09, 0x06,             /* Usage (Keyboard) */
    0xa1, 0x01,             /* Collection (Application) */
    0x85, REPORT_ID_KEYBOARD,
    0x05, 0x07,             /*   Usage Page (Keyboard/Keypad) */
    0x19, HID_KEYBOARD_LEFT_CONTROL,
    0x29, HID_KEYBOARD_RIGHT_GUI,
    0x15, 0x00,             /*   Logical Minimum (0) */
    0x25, 0x01,             /*   Logical Maximum (1) */
    0x75, 0x01,             /*   Report Size (1) */
    0x95, 0x08,             /*   Report Count (8) */
    0x81, 0x02,             /*   Input (Data, Variable, Absolute) */
    0x19, 0x00,             /*   Usage Minimum (0) */
    0x29, HID_KEYBOARD_EX_SEL,
    0x26, HID_KEYBOARD_EX_SEL, 0x00, /* Logical Maximum */
    0x75, 0x08,             /*   Report Size (8) */
    0x95, KEYBOARD_KEYS,    /*   Report Count */
    0x81, 0x00,             /*   Input (Data, Array, Absolute) */
    0xc0,                   /* End Collection */

    /* Consumer control: one 16-bit usage, 0 when released */
    0x05, 0x0c,             /* Usage Page (Consumer) */
    0x09, 0x01,             /* Usage (Consumer Control) */
    0xa1, 0x01,             /* Collection (Application) */
    0x85, REPORT_ID_CONSUMER,
    0x15, 0x00,             /*   Logical Minimum (0) */
    0x26, 0xff, 0x03,       /*   Logical Maximum (0x3ff) */
    0x19, 0x00,             /*   Usage Minimum (0) */
    0x2a, 0xff, 0x03,       /*   Usage Maximum (0x3ff) */
    0x75, 0x10,             /*   Report Size (16) */
    0x95, 0x01,             /*   Report Count (1) */
    0x81, 0x00,             /*   Input (Data, Array, Absolute) */
    0xc0,                   /* End Collection */
};

/* A key release the host has not taken yet, sent before the next report */
static unsigned char pending_release[REPORT_LENGTH];
static size_t pending_release_len;

static bool write_file(const char *path, const void *data, size_t len)
{
    int fd = open(path, O_WRONLY);
    if (fd < 0)
        return false;
    bool ok = write(fd, data, len) == (ssize_t)len;
    close(fd);
    return ok;
}

/* Set up the function once. Its attributes can't change while it is linked
 * into a configuration, so it is created with them and then kept: the
 * gadget only links and unlinks it. */
static bool hid_function_create(void)
{
    if (access(HID_FUNC, F_OK) == 0)
        return true;

    if (mkdir(HID_FUNC, 0755) != 0)
    {
        logf("hid: mkdir failed (%d)", errno);
        return false;
    }

    sysfs_set_int(HID_FUNC "/subclass", 0);
    sysfs_set_int(HID_FUNC "/protocol", 0);
    sysfs_set_int(HID_FUNC "/report_length", REPORT_LENGTH);
    /* Host-to-device reports are not used: no OUT endpoint */
    sysfs_set_int(HID_FUNC "/no_out_endpoint", 1);
    /* bInterval: 10 ms full speed, 1 ms (2^(4-1) microframes) high speed.
     * This kernel shows 0 for both until they are set. */
    sysfs_set_int(HID_FUNC "/fs_ep_interval", 10);
    sysfs_set_int(HID_FUNC "/hs_ep_interval", 4);

    if (!write_file(HID_FUNC "/report_desc", report_desc, sizeof(report_desc)))
    {
        logf("hid: report_desc failed (%d)", errno);
        rmdir(HID_FUNC);
        return false;
    }
    return true;
}

bool usb_hid_hiby_link(void)
{
    if (!hid_function_create())
        return false;
    if (symlink(HID_FUNC, HID_FUNC_LINK) != 0 && errno != EEXIST)
    {
        logf("hid: link failed (%d)", errno);
        return false;
    }
    return true;
}

void usb_hid_hiby_unlink(void)
{
    unlink(HID_FUNC_LINK);
    pending_release_len = 0;
}

/* One report to the host. /dev/hidg0 takes one report at a time: a write
 * while the previous report is still waiting for the host's poll fails
 * with EAGAIN, so retry for a while, yielding to the other threads.
 *
 * The node is opened for each write and not held while yielding: on this
 * 4.4 kernel, an f_hid that gets unbound under an open file is freed
 * underneath it. Opening fails once it is unbound. */
static bool hid_write(const unsigned char *buf, size_t len)
{
    for (int tries = 0; tries < 20; tries++)
    {
        int fd = open(HID_DEV, O_WRONLY | O_NONBLOCK);
        if (fd < 0)
            return false;       /* not bound, or no host */

        ssize_t n = write(fd, buf, len);
        int err = errno;
        close(fd);

        if (n == (ssize_t)len)
            return true;
        if (n >= 0 || err != EAGAIN)
        {
            logf("hid: write failed (%d)", err);
            return false;
        }
        sleep(1);               /* one tick */
    }
    return false;
}

static size_t report_keyboard(unsigned char *buf, int id)
{
    int key, i = 2;

    memset(buf, 0, LEN_KEYBOARD);
    buf[0] = REPORT_ID_KEYBOARD;

    /* Each byte of id is a key; modifier keys are bits in their own byte */
    while ((key = id & 0xff) && i < LEN_KEYBOARD)
    {
        if (key >= HID_KEYBOARD_LEFT_CONTROL && key <= HID_KEYBOARD_RIGHT_GUI)
            buf[1] |= 1 << (key - HID_KEYBOARD_LEFT_CONTROL);
        else
            buf[i++] = key;
        id >>= 8;
    }
    return LEN_KEYBOARD;
}

static size_t report_consumer(unsigned char *buf, int id)
{
    buf[0] = REPORT_ID_CONSUMER;
    buf[1] = id & 0xff;
    buf[2] = (id >> 8) & 0xff;
    return LEN_CONSUMER;
}

static size_t report_build(unsigned char *buf, usage_page_t usage_page, int id)
{
    switch (usage_page)
    {
        case HID_USAGE_PAGE_KEYBOARD_KEYPAD:
            return report_keyboard(buf, id);
        case HID_USAGE_PAGE_CONSUMER:
            return report_consumer(buf, id);
        default:
            logf("hid: usage page %d not supported", usage_page);
            return 0;
    }
}

/* The release of a pressed key. If the host doesn't take it now, it is
 * kept and sent before the next report: a press must never be left
 * without its release, or the host keeps the key down. */
static void key_release(unsigned char *buf, size_t len)
{
    memset(buf + 1, 0, len - 1);
    if (!hid_write(buf, len))
    {
        memcpy(pending_release, buf, len);
        pending_release_len = len;
    }
}

static bool key_press(usage_page_t usage_page, int id,
                      unsigned char *buf, size_t *len)
{
    *len = report_build(buf, usage_page, id);
    if (!*len)
        return false;

    if (pending_release_len)
    {
        if (!hid_write(pending_release, pending_release_len))
            return false;
        pending_release_len = 0;
    }

    logf("hid: press page %d id 0x%x", usage_page, id);
    return hid_write(buf, *len);
}

void usb_hid_send(usage_page_t usage_page, int id)
{
    unsigned char buf[REPORT_LENGTH];
    size_t len;

    if (key_press(usage_page, id, buf, &len))
        key_release(buf, len);
}

void usb_hid_hiby_key_down(usage_page_t usage_page, int id)
{
    unsigned char buf[REPORT_LENGTH];
    size_t len;

    key_press(usage_page, id, buf, &len);
}

void usb_hid_hiby_key_up(usage_page_t usage_page)
{
    unsigned char buf[REPORT_LENGTH];
    size_t len = report_build(buf, usage_page, 0);

    if (len)
        key_release(buf, len);
}
