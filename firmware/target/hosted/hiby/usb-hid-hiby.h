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
#ifndef __USB_HID_HIBY_H__
#define __USB_HID_HIBY_H__

#include <stdbool.h>
#include "usbstack/usb_hid_usage_tables.h"

/* Link the HID function into the gadget's configuration (creating it the
 * first time), or take it out again. Only while the gadget is unbound. */
bool usb_hid_hiby_link(void);
void usb_hid_hiby_unlink(void);

/* usb_hid_send() presses a key and releases it. These hold one down
 * until it is let go, e.g. fast forward for as long as a button is held.
 * Any other report (usb_hid_send()) on the same page also lets it go. */
void usb_hid_hiby_key_down(usage_page_t usage_page, int id);
void usb_hid_hiby_key_up(usage_page_t usage_page);

#endif /* __USB_HID_HIBY_H__ */
