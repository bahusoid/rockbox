/***************************************************************************
 *             __________               __   ___.
 *   Open      \______   \ ____   ____ |  | _\_ |__   _______  ___
 *   Source     |       _//  _ \_/ ___\|  |/ /| __ \ /  _ \  \/  /
 *   Jukebox    |    |   (  <_> )  \___|    < | \_\ (  <_> > <  <
 *   Firmware   |____|_  /\____/ \___  >__|_ \|___  /\____/__/\_ \
 *                     \/            \/     \/    \/            \/
 *
 * Copyright (C) 2026 by Michael McAllister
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
#ifndef __USB_DAC_HIBY_H__
#define __USB_DAC_HIBY_H__

#include <stdbool.h>

/**
 * Host PCM for the HiBy USB DAC gadget mode: plays /dev/uac_sa through
 * the PCM mixer, at whatever rate the host picked.
 *
 * The gadget driver attaches the DAC once the uac_sa function is bound and
 * detaches it before tearing the function down. In between, the DAC takes
 * the output (stops local playback, starts the pump) only while a computer
 * has the device configured; usb_audio_get_active() says whether it does.
 * The output follows the rate of the host's stream.
 *
 * usb_dac_attach() returns false if the uac_sa device never appears; the
 * caller should fall back to a safe USB mode.
 */
bool usb_dac_attach(void);
void usb_dac_detach(void);
/* Attached, whether or not a computer is connected */
bool usb_dac_attached(void);
/* USB power came or went (tick context) */
void usb_dac_power_changed(void);

/* Something else plays now (the Bluetooth receiver): the DAC gives the
 * output back and doesn't take it until unblocked */
void usb_dac_set_blocked(bool blocked);

/* Whether the host sent anything but silence within the last second */
bool usb_dac_has_sound(void);

/* The output's sample rate while the DAC has it, else 0 */
unsigned int usb_dac_get_rate(void);

#endif /* __USB_DAC_HIBY_H__ */
