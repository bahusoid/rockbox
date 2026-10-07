/***************************************************************************
 *             __________               __   ___.
 *   Open      \______   \ ____   ____ |  | _\_ |__   _______  ___
 *   Source     |       _//  _ \_/ ___\|  |/ /| __ \ /  _ \  \/  /
 *   Jukebox    |    |   (  <_> )  \___|    < | \_\ (  <_> > <  <
 *   Firmware   |____|_  /\____/ \___  >__|_ \|___  /\____/__/\_ \
 *                     \/            \/     \/    \/            \/
 *
 * Copyright (C) 2016 Amaury Pouly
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
#ifndef __PCM_ALSA_RB_H__
#define __PCM_ALSA_RB_H__

#include <config.h>
#include <limits.h>
#include <stdbool.h>

#if defined(HAVE_ALSA_32BIT)

/* Set the PCM volume in dB: each sample with have this volume applied digitally
 * before being sent to ALSA. Effective range -79 dB to 0 dB */
void pcm_set_mixer_volume(int vol_db_l, int vol_db_r);
#endif

/* These two should be invoked in your audiohw_preinit() call! */
void pcm_alsa_set_playback_device(const char *device);
#if defined(HAVE_RECORDING)
void pcm_alsa_set_capture_device(const char *device);
#endif

unsigned int pcm_alsa_get_rate(void);
unsigned int pcm_alsa_get_xruns(void);

/* Output routing for hot-pluggable devices (e.g. Bluetooth sinks, see the
 * pcm_alsa_device_is_hotplug() hook). These may block: call them from a
 * pthread only, never from a Rockbox thread, and from one thread at a time.
 * Playback carries on across a switch.
 *
 * pcm_alsa_route_hotplug: open and configure the device on its own thread
 *   (the current output keeps playing meanwhile), then switch to it.
 *   Returns 0, or <0 if it could not be opened within open_timeout_ms (the
 *   current output is kept then).
 * pcm_alsa_route_local: back to the local device. silent_start primes it
 *   with silence first, for when the caller is about to pause anyway.
 * pcm_alsa_route_hold: no output at all until the next route call; the
 *   stream just waits (e.g. while the Bluetooth codec is renegotiated).
 *
 * Both of the latter release the previous hot-plug device and wait (bounded)
 * for it to be closed. */
int pcm_alsa_route_hotplug(const char *device, int open_timeout_ms);
void pcm_alsa_route_local(bool silent_start);
void pcm_alsa_route_hold(void);

#endif /* __PCM_ALSA_RB_H__ */
