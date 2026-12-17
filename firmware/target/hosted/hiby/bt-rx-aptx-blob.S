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

/* The aptX shim (bt-rx-aptx-shim.c, built as a shared object by
 * hibyos.make), carried in the binary: receiver mode writes it out for
 * BlueALSA to preload. */

    .section .rodata
    .balign 4
    .global bt_rx_aptx_shim
    .type   bt_rx_aptx_shim, @object
bt_rx_aptx_shim:
    .incbin BT_RX_APTX_SHIM
    .global bt_rx_aptx_shim_end
bt_rx_aptx_shim_end:
    .size   bt_rx_aptx_shim, bt_rx_aptx_shim_end - bt_rx_aptx_shim
