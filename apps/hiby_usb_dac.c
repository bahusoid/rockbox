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

/* USB-DAC screen: what "Now Playing" shows while the USB DAC plays the
 * computer's audio and local playback is off. With USB HID on, the media
 * keys and the on-screen controls go to the computer as USB media keys
 * (held next/previous: fast forward/rewind, a step at a time);
 * the volume keys stay the player's own (its output is the DAC's volume). */

#include "config.h"

#if defined(HAVE_HOST_USB_AUDIO) && !defined(SIMULATOR)

#include <stdio.h>

#include "system.h"
#include "kernel.h"
#include "action.h"
#include "backlight.h"
#include "font.h"
#include "lang.h"
#include "misc.h"
#include "powermgmt.h"
#include "root_menu.h"
#include "screens.h"
#include "settings.h"
#include "sound.h"
#include "talk.h"
#include "usb.h"
#include "viewport.h"
#include "gui/statusbar-skinned.h"
#ifdef HAVE_TOUCHSCREEN
#include "touchscreen.h"
#endif
#ifdef USB_ENABLE_HID
#include "usbstack/usb_hid.h"
#endif
#include "usb-dac-hiby.h"
#include "hiby_usb_dac.h"

enum { CTL_PREV, CTL_PLAY_PAUSE, CTL_NEXT };

struct dac_layout
{
    struct viewport parent;
    struct viewport title;
    struct viewport rate;
    struct viewport controls;
    struct viewport volume;
    bool show_controls;
};

static struct dac_layout layouts[NB_SCREENS];

static bool hid_enabled(void)
{
#ifdef USB_ENABLE_HID
    return global_settings.usb_hid;
#else
    return false;
#endif
}

static void row(struct dac_layout *l, struct viewport *vp, int y, int h)
{
    int margin = font_get(l->parent.font)->height / 2;

    *vp = l->parent;
    vp->x = l->parent.x + margin;
    vp->width = l->parent.width - 2 * margin;
    vp->y = y;
    vp->height = h;
    vp->flags |= VP_FLAG_ALIGN_CENTER;
}

static void layout(struct dac_layout *l)
{
    const struct viewport *p = &l->parent;
    int fh = font_get(p->font)->height;
    int y = p->y + fh;
    int bottom = p->y + p->height - fh;
    int controls_h;

    row(l, &l->title, y, fh);
    y += fh * 3 / 2;
    row(l, &l->rate, y, fh);
    y += fh * 2;

    bottom -= fh;
    row(l, &l->volume, bottom, fh);
    bottom -= fh / 2;

    controls_h = MIN(2 * fh, bottom - y);
    l->show_controls = controls_h >= fh;
    if (l->show_controls)
        row(l, &l->controls, bottom - controls_h, controls_h);
}

/* A filled triangle: its base at x0 (2*half high), its tip at x1 */
static void triangle(struct screen *d, int x0, int x1, int cy, int half)
{
    int n = x1 > x0 ? x1 - x0 : x0 - x1;

    for (int i = 0; i <= n; i++)
    {
        int h = n ? half * (n - i) / n : half;
        d->vline(x1 > x0 ? x0 + i : x0 - i, cy - h, cy + h);
    }
}

static void draw_text(struct screen *d, struct viewport *vp, const char *text)
{
    d->set_viewport(vp);
    d->clear_viewport();
    d->puts_scroll(0, 0, text);
    d->update_viewport();
}

static void draw_controls(struct screen *d, struct viewport *vp, bool playing)
{
    int h = vp->height;
    int half = h * 3 / 10;
    int bar = MAX(2, half / 4);
    int cy = h / 2;

    d->set_viewport(vp);
    d->clear_viewport();

    for (int i = CTL_PREV; i <= CTL_NEXT; i++)
    {
        int cx = vp->width * (2 * i + 1) / 6;

        switch (i)
        {
            case CTL_PREV:
                d->fillrect(cx - half, cy - half, bar, 2 * half + 1);
                triangle(d, cx + half, cx - half + bar, cy, half);
                break;
            case CTL_PLAY_PAUSE:
                if (playing)
                {
                    d->fillrect(cx - half * 3 / 4, cy - half, half / 2, 2 * half + 1);
                    d->fillrect(cx + half / 4, cy - half, half / 2, 2 * half + 1);
                }
                else
                {
                    triangle(d, cx - half * 3 / 4, cx + half, cy, half);
                }
                break;
            case CTL_NEXT:
                triangle(d, cx - half, cx + half - bar, cy, half);
                d->fillrect(cx + half - bar + 1, cy - half, bar, 2 * half + 1);
                break;
        }
    }

    d->update_viewport();
}

static void draw_volume(struct screen *d, struct dac_layout *l)
{
    char vol[32], buf[64];

    format_sound_value(vol, sizeof(vol), SOUND_VOLUME, global_status.volume);
    snprintf(buf, sizeof(buf), "%s: %s", str(LANG_VOLUME), vol);
    draw_text(d, &l->volume, buf);
}

/* The rate of the computer's stream */
static void draw_rate(struct screen *d, struct dac_layout *l, unsigned int rate)
{
    char buf[32];

    snprintf(buf, sizeof(buf), "%u.%u kHz", rate / 1000, (rate % 1000) / 100);
    draw_text(d, &l->rate, buf);
}

static void draw_all(struct screen *d, struct dac_layout *l, bool playing,
                     unsigned int rate)
{
    struct viewport *last = d->set_viewport(&l->parent);

    d->clear_viewport();
    d->update_viewport();

    draw_text(d, &l->title, str(LANG_USB_DAC_ACTIVE));
    draw_rate(d, l, rate);
    if (l->show_controls && hid_enabled())
        draw_controls(d, &l->controls, playing);
    draw_volume(d, l);

    d->set_viewport(last);
}

static void control(int ctl)
{
#ifdef USB_ENABLE_HID
    static const int usage[] =
    {
        [CTL_PREV]       = HID_CONSUMER_USAGE_SCAN_PREVIOUS_TRACK,
        [CTL_PLAY_PAUSE] = HID_CONSUMER_USAGE_PLAY_PAUSE,
        [CTL_NEXT]       = HID_CONSUMER_USAGE_SCAN_NEXT_TRACK,
    };

    if (hid_enabled())
        usb_hid_send(HID_USAGE_PAGE_CONSUMER, usage[ctl]);
#else
    (void)ctl;
#endif
}

/* Held next/previous seek with fast forward/rewind key presses, one per
 * SEEK_STEP_INTERVAL. Not one key held down: the computer auto-repeats a
 * held key itself, and e.g. GNOME seeks 45 s for each repeat, ~30 times a
 * second. Each press is one step of the computer's (its size is up to the
 * computer and the player). */
#define SEEK_STEP_INTERVAL (HZ / 2)

static void seek_step(int dir)
{
#ifdef USB_ENABLE_HID
    if (hid_enabled())
        usb_hid_send(HID_USAGE_PAGE_CONSUMER, dir > 0 ?
                     HID_CONSUMER_USAGE_FAST_FORWARD :
                     HID_CONSUMER_USAGE_REWIND);
#else
    (void)dir;
#endif
}

#ifdef HAVE_TOUCHSCREEN
static void touch(void)
{
    struct dac_layout *l = &layouts[SCREEN_MAIN];
    struct gesture_event g;

    if (!l->show_controls || !hid_enabled() ||
        !action_gesture_get_event_in_vp(&g, &l->controls) || g.id != GESTURE_TAP)
        return;

    if (g.x < l->controls.width / 3)
        control(CTL_PREV);
    else if (g.x < l->controls.width * 2 / 3)
        control(CTL_PLAY_PAUSE);
    else
        control(CTL_NEXT);
}
#endif

int usb_dac_screen(void)
{
    int ret = GO_TO_PREVIOUS;
    bool full = true, done = false, was_lit = true;
    bool seeking = false;
    long next_seek = 0;
    bool playing = usb_dac_has_sound();
    unsigned int rate = usb_dac_get_rate();
    int last_volume = global_status.volume;
#ifdef HAVE_TOUCHSCREEN
    enum touchscreen_mode old_mode = touchscreen_get_mode();
    touchscreen_set_mode(TOUCHSCREEN_POINT);
    action_gesture_reset();
#endif

    /* Not the WPS activity, under which the skin engine clears the screen
     * on each full statusbar update. Touchscreen exemptions treat this one
     * as the WPS. */
    push_current_activity(ACTIVITY_REMOTE_PLAYBACK);

    FOR_NB_SCREENS(i)
    {
        screens[i].scroll_stop();
        sb_set_persistent_title(str(LANG_USB_DAC), Icon_Audio, i);
        viewportmanager_theme_enable(i, true, &layouts[i].parent);
        layout(&layouts[i]);
    }

    if (global_settings.talk_menu)
        talk_id(LANG_USB_DAC_ACTIVE, false);

    action_wait_for_release();

    while (!done && usb_audio_get_active())
    {
        bool lit = is_backlight_on(false);
        bool now_playing = usb_dac_has_sound();
        unsigned int now_rate = usb_dac_get_rate();
        bool redraw_volume = global_status.volume != last_volume;

        if (now_playing)
            reset_poweroff_timer();
        if (lit && !was_lit)
            full = true;
        was_lit = lit;
        last_volume = global_status.volume;

        /* Nothing to draw for while the screen is dark */
        if (lit)
        {
            FOR_NB_SCREENS(i)
            {
                struct screen *d = &screens[i];
                struct dac_layout *l = &layouts[i];
                struct viewport *last = d->set_viewport(NULL);

                if (full)
                    draw_all(d, l, now_playing, now_rate);
                else
                {
                    if (now_rate != rate)
                        draw_rate(d, l, now_rate);
                    if (now_playing != playing && l->show_controls &&
                        hid_enabled())
                        draw_controls(d, &l->controls, now_playing);
                    if (redraw_volume)
                        draw_volume(d, l);
                }
                d->set_viewport(last);
            }
            full = false;
        }
        playing = now_playing;
        rate = now_rate;

        /* Soft keylock works here as in the WPS */
        int action = get_action(CONTEXT_WPS|ALLOW_SOFTLOCK, HZ / 4);
        switch (action)
        {
            case ACTION_NONE:
                break;

            case ACTION_WPS_PLAY:
                control(CTL_PLAY_PAUSE);
                break;
            case ACTION_WPS_SKIPNEXT:
                control(CTL_NEXT);
                break;
            case ACTION_WPS_SKIPPREV:
                control(CTL_PREV);
                break;
            case ACTION_WPS_SEEKFWD:
            case ACTION_WPS_SEEKBACK:
                /* Repeats while held: a step now and then every interval */
                if (!seeking || TIME_AFTER(current_tick, next_seek))
                {
                    seek_step(action == ACTION_WPS_SEEKFWD ? 1 : -1);
                    next_seek = current_tick + SEEK_STEP_INTERVAL;
                }
                seeking = true;
                break;
            case ACTION_WPS_STOPSEEK:
                seeking = false;
                break;

            case ACTION_WPS_BROWSE:
            case ACTION_WPS_VOLUP:
                adjust_volume(1);
                break;
            case ACTION_WPS_HOTKEY:
            case ACTION_WPS_VOLDOWN:
                adjust_volume(-1);
                break;

            case ACTION_WPS_CONTEXT:
            case ACTION_WPS_STOP:
            case ACTION_WPS_MENU:
            case ACTION_STD_CANCEL:
                done = true;
                break;

            // case ACTION_REDRAW:
            //     full = true;
            //     break;

#ifdef HAVE_TOUCHSCREEN
            case ACTION_TOUCHSCREEN:
                touch();
                break;
#endif

            default:
                if (default_event_handler(action) == SYS_USB_CONNECTED)
                {
                    ret = GO_TO_ROOT;
                    done = true;
                }
                else if (IS_SYSEVENT(action))
                    full = true;
                break;
        }
    }

    FOR_NB_SCREENS(i)
    {
        screens[i].scroll_stop();
        viewportmanager_theme_undo(i, false);
    }
    pop_current_activity();

#ifdef HAVE_TOUCHSCREEN
    touchscreen_set_mode(old_mode);
#endif

    return ret;
}

#endif /* HAVE_HOST_USB_AUDIO && !SIMULATOR */
