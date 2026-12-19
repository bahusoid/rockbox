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

/* Rockbox's connection to the system bus, for the Bluetooth code: kept up
 * by a thread of its own, which also takes in what comes to us. */

#ifndef BT_BUS_HIBY_H
#define BT_BUS_HIBY_H

#include "dbus-hiby.h"

/* For dbus_send() from any thread. Sends fail while the bus is down. */
extern struct dbus_conn hiby_bt_bus;

/* Start the thread. Once, from hiby_bt_init(). */
void hiby_bt_bus_init(void);

#endif /* BT_BUS_HIBY_H */
