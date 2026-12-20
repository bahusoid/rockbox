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

/* Bluetooth receiver screen: a small "while playing" screen for what a PC
 * or phone plays to us over Bluetooth. Receiver mode lasts exactly as long
 * as this screen is up. */

#include "config.h"

#if defined(HAVE_BT_RECEIVER) && !defined(SIMULATOR)

#include <stdio.h>
#include <string.h>

#include "system.h"
#include "kernel.h"
#include "action.h"
#include "audio.h"
#include "backlight.h"
#include "font.h"
#include "lang.h"
#include "misc.h"
#include "powermgmt.h"
#include "screens.h"
#include "settings.h"
#include "splash.h"
#include "sound.h"
#include "talk.h"
#include "usb.h"
#include "viewport.h"
#include "gui/scrollbar.h"
#include "gui/statusbar-skinned.h"
#ifdef HAVE_TOUCHSCREEN
#include "touchscreen.h"
#endif
#include "bt-hiby.h"
#include "bt-rx-hiby.h"
#ifdef HAVE_HOST_USB_AUDIO
#include "usb-dac-hiby.h"
#endif
#include "hiby_bluetooth.h"

#define RX_TEXT_LINES 4     /* sender, title, artist, album */
#define RX_INFO_LINES 2     /* stream, volumes */

struct rx_layout
{
    struct viewport parent;
    struct viewport text[RX_TEXT_LINES];
    struct viewport progress;
    struct viewport controls;
    struct viewport info[RX_INFO_LINES];
    int font_h;
    int bar_h;
    bool show_progress;
    bool show_controls;
};

static struct rx_layout layouts[NB_SCREENS];

static void row(struct rx_layout *l, struct viewport *vp, int y, int h, int margin)
{
    *vp = l->parent;
    vp->x = l->parent.x + margin;
    vp->width = l->parent.width - 2 * margin;
    vp->y = y;
    vp->height = h;
}

static void layout(struct rx_layout *l)
{
    const struct viewport *p = &l->parent;
    int fh = font_get(p->font)->height;
    int margin = fh / 2;
    int y = p->y + fh / 2;
    int bottom = p->y + p->height;
    int progress_h, controls_h;

    l->font_h = fh;
    l->bar_h = MAX(4, fh / 3);

    for (int i = 0; i < RX_TEXT_LINES; i++)
    {
        row(l, &l->text[i], y, fh, margin);
        l->text[i].flags |= VP_FLAG_ALIGN_CENTER;
        y += fh + (i == 0 ? fh / 2 : 0);
    }
    y += fh / 2;

    progress_h = l->bar_h + fh / 4 + fh;
    row(l, &l->progress, y, progress_h, margin);
    y += progress_h + fh / 2;

    for (int i = RX_INFO_LINES - 1; i >= 0; i--)
    {
        bottom -= fh;
        row(l, &l->info[i], bottom, fh, margin);
        l->info[i].flags |= VP_FLAG_ALIGN_CENTER;
    }
    bottom -= fh / 2;

    l->show_progress = l->progress.y + l->progress.height <= l->info[0].y;

    controls_h = MIN(2 * fh, bottom - y);
    l->show_controls = controls_h >= fh;
    if (l->show_controls)
        row(l, &l->controls, bottom - controls_h, controls_h, margin);
}

/* ---- drawing ---- */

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

/* A sender whose player reports nothing (e.g. no media session behind
 * it) may say "stopped" while it plays: then the audio tells */
static bool rx_is_playing(const struct hiby_bt_rx_info *info)
{
    switch (info->status)
    {
        case HIBY_BT_RX_PLAYING:
        case HIBY_BT_RX_SEEKING:
            return true;
        case HIBY_BT_RX_PAUSED:
            return false;
        default:
            return info->streaming;
    }
}

static bool rx_has_track(const struct hiby_bt_rx_info *info)
{
    return info->connected && info->has_player &&
           (info->title[0] || info->artist[0]);
}

static unsigned long rx_elapsed(const struct hiby_bt_rx_info *info)
{
    unsigned long pos = info->position_ms;

    if (info->status == HIBY_BT_RX_PLAYING)
        pos += (unsigned long)(current_tick - info->position_tick) * (1000 / HZ);
    if (info->duration_ms && pos > info->duration_ms)
        pos = info->duration_ms;
    return pos;
}

static void draw_text(struct screen *d, struct viewport *vp, const char *text)
{
    d->scroll_stop_viewport(vp);
    d->set_viewport(vp);
    d->clear_viewport();
    if (text && text[0])
        d->puts_scroll(0, 0, text);
    d->update_viewport();
}

static void draw_controls(struct screen *d, struct rx_layout *l, bool playing)
{
    struct viewport *vp = &l->controls;
    int h = vp->height;
    int half = h * 3 / 10;
    int bar = MAX(2, half / 4);
    int cy = h / 2;

    d->set_viewport(vp);
    d->clear_viewport();

    for (int i = 0; i < 3; i++)
    {
        int cx = vp->width * (2 * i + 1) / 6;

        switch (i)
        {
            case 0: /* previous */
                d->fillrect(cx - half, cy - half, bar, 2 * half + 1);
                triangle(d, cx + half, cx - half + bar, cy, half);
                break;
            case 1: /* play / pause */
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
            case 2: /* next */
                triangle(d, cx - half, cx + half - bar, cy, half);
                d->fillrect(cx + half - bar + 1, cy - half, bar, 2 * half + 1);
                break;
        }
    }

    d->update_viewport();
}

static void draw_progress(struct screen *d, struct rx_layout *l,
                          const struct hiby_bt_rx_info *info)
{
    struct viewport *vp = &l->progress;
    unsigned long elapsed = rx_elapsed(info);
    char buf[32];
    int y = l->bar_h + l->font_h / 4;
    int w;

    d->set_viewport(vp);
    d->clear_viewport();

    if (rx_has_track(info) &&
        (info->duration_ms || info->status == HIBY_BT_RX_PLAYING ||
         info->status == HIBY_BT_RX_PAUSED))
    {
        if (info->duration_ms)
        {
            gui_scrollbar_draw(d, 0, 0, vp->width, l->bar_h,
                               info->duration_ms, 0, elapsed, HORIZONTAL);
            format_time(buf, sizeof(buf), elapsed);
            d->putsxy(0, y, buf);
            format_time(buf, sizeof(buf), info->duration_ms);
            d->getstringsize(buf, &w, NULL);
            d->putsxy(vp->width - w, y, buf);
        }
        else
        {
            format_time(buf, sizeof(buf), elapsed);
            d->getstringsize(buf, &w, NULL);
            d->putsxy((vp->width - w) / 2, y, buf);
        }
    }

    d->update_viewport();
}

static void draw_info(struct screen *d, struct rx_layout *l,
                      const struct hiby_bt_rx_info *info)
{
    char vol[32];
    char buf[96];

    buf[0] = '\0';
    if (info->connected && (info->codec[0] || info->rate))
    {
        if (info->rate)
            snprintf(buf, sizeof(buf), "%s  %u.%u kHz", info->codec,
                     info->rate / 1000, (info->rate % 1000) / 100);
        else
            snprintf(buf, sizeof(buf), "%s", info->codec);
    }
    draw_text(d, &l->info[0], buf);

    format_sound_value(vol, sizeof(vol), SOUND_VOLUME, global_status.volume);
    if (info->connected && info->volume >= 0)
        snprintf(buf, sizeof(buf), "%s: %s   %s: %d%%", str(LANG_VOLUME), vol,
                 str(LANG_BT_RECEIVER_SENDER), info->volume * 100 / 127);
    else
        snprintf(buf, sizeof(buf), "%s: %s", str(LANG_VOLUME), vol);
    draw_text(d, &l->info[1], buf);
}

static void draw_all(struct screen *d, struct rx_layout *l,
                     const struct hiby_bt_rx_info *info)
{
    const char *text[RX_TEXT_LINES] = { NULL, NULL, NULL, NULL };
    struct viewport *last = d->set_viewport(&l->parent);

    d->clear_viewport();
    d->update_viewport();

    if (!info->connected)
    {
        text[1] = (const char *)str(LANG_BT_RECEIVER_WAITING);
        text[2] = (const char *)str(LANG_BT_RECEIVER_HINT);
        text[3] = info->local_name;
    }
    else
    {
        text[0] = info->name[0] ? info->name : info->mac;
        if (rx_has_track(info))
        {
            text[1] = info->title[0] ? info->title : (const char *)str(LANG_UNKNOWN);
            text[2] = info->artist;
            text[3] = info->album;
        }
        else
        {
            text[1] = (const char *)str(info->streaming ? LANG_BT_RECEIVER_RECEIVING :
                                            LANG_BT_CONNECTED);
        }
    }

    for (int i = 0; i < RX_TEXT_LINES; i++)
        draw_text(d, &l->text[i], text[i]);

    if (l->show_progress)
        draw_progress(d, l, info);
    if (l->show_controls && info->connected)
        draw_controls(d, l, rx_is_playing(info));
    draw_info(d, l, info);

    d->set_viewport(last);
}

/* ---- the screen ---- */

static void control(enum hiby_bt_rx_ctl ctl)
{
    hiby_bt_rx_control(ctl);
}

#ifdef HAVE_TOUCHSCREEN
static void touch(const struct hiby_bt_rx_info *info)
{
    struct rx_layout *l = &layouts[SCREEN_MAIN];
    struct gesture_event g;

    if (!info->connected || !l->show_controls ||
        !action_gesture_get_event_in_vp(&g, &l->controls) || g.id != GESTURE_TAP)
        return;

    if (g.x < l->controls.width / 3)
        control(HIBY_BT_RX_CTL_PREV);
    else if (g.x < l->controls.width * 2 / 3)
        control(HIBY_BT_RX_CTL_PLAY_PAUSE);
    else
        control(HIBY_BT_RX_CTL_NEXT);
}
#endif

static void receiver_screen(void)
{
    struct hiby_bt_rx_info info;
    unsigned int gen = 0;
    bool full = true, redraw_info = false;
    bool was_streaming = false, was_lit = true;
    bool seeking = false;
    int last_volume = global_status.volume;
    long last_sec = -1;
    bool done = false;
#ifdef HAVE_TOUCHSCREEN
    enum touchscreen_mode old_mode = touchscreen_get_mode();
    touchscreen_set_mode(TOUCHSCREEN_POINT);
    action_gesture_reset();
#endif

    /* A "Now Playing": touchscreen exemptions treat it as the WPS */
    push_current_activity(ACTIVITY_REMOTE_PLAYBACK);

    FOR_NB_SCREENS(i)
    {
        screens[i].scroll_stop();
        sb_set_persistent_title(str(LANG_BT_RECEIVER), Icon_Audio, i);
        viewportmanager_theme_enable(i, true, &layouts[i].parent);
        layout(&layouts[i]);
    }

    if (global_settings.talk_menu)
        talk_id(LANG_BT_RECEIVER, false);

    action_wait_for_release();

    while (!done)
    {
        unsigned int g = hiby_bt_rx_generation();
        bool lit = is_backlight_on(false);
        long sec;

        hiby_bt_rx_audio_service();
        hiby_bt_rx_get_info(&info);

        if (g != gen || info.streaming != was_streaming)
            full = true;
        if (global_status.volume != last_volume)
            redraw_info = true;
        if (lit && !was_lit)
            full = true;
        gen = g;
        was_streaming = info.streaming;
        last_volume = global_status.volume;
        was_lit = lit;

        if (info.streaming)
            reset_poweroff_timer();

        /* Nothing to draw for while the screen is dark */
        if (lit)
        {
            sec = (long)(rx_elapsed(&info) / 1000);
            FOR_NB_SCREENS(i)
            {
                struct screen *d = &screens[i];
                struct rx_layout *l = &layouts[i];
                struct viewport *last = d->set_viewport(NULL);

                if (full)
                {
                    draw_all(d, l, &info);
                }
                else
                {
                    if (redraw_info)
                        draw_info(d, l, &info);
                    if (sec != last_sec && l->show_progress)
                        draw_progress(d, l, &info);
                }
                d->set_viewport(last);
            }
            full = redraw_info = false;
            last_sec = sec;
        }

        /* Soft keylock works here as in the WPS */
        int action = get_action(CONTEXT_WPS|ALLOW_SOFTLOCK, HZ / 4);
        switch (action)
        {
            case ACTION_NONE:
                break;

            case ACTION_WPS_PLAY:
                control(HIBY_BT_RX_CTL_PLAY_PAUSE);
                break;
            case ACTION_WPS_SKIPNEXT:
                control(HIBY_BT_RX_CTL_NEXT);
                break;
            case ACTION_WPS_SKIPPREV:
                control(HIBY_BT_RX_CTL_PREV);
                break;
            case ACTION_WPS_SEEKFWD:
            case ACTION_WPS_SEEKBACK:
                /* Held: the sender seeks until we say stop */
                if (!seeking)
                    control(action == ACTION_WPS_SEEKFWD ?
                            HIBY_BT_RX_CTL_FFWD : HIBY_BT_RX_CTL_REWIND);
                seeking = true;
                break;
            case ACTION_WPS_STOPSEEK:
                if (seeking)
                    control(HIBY_BT_RX_CTL_STOP_SEEK);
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
                touch(&info);
                break;
#endif

            default:
                if (default_event_handler(action) == SYS_USB_CONNECTED)
                    done = true;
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
}

/* Run cmd on the Bluetooth manager thread and wait for it here, with the
 * Rockbox sleep(), so the UI stays alive */
static int rx_wait_cmd(const struct hiby_bt_cmd *cmd)
{
    int result = HIBY_BT_ERR_BUSY;

    for (int tries = 0; !hiby_bt_cmd_start(cmd); tries++)
    {
        if (tries >= 100)
            return HIBY_BT_ERR_BUSY;
        sleep(HZ / 20);
    }

    while (!hiby_bt_cmd_poll(&result))
        sleep(HZ / 20);

    return result;
}

static void receiver_run(void)
{
    struct hiby_bt_cmd cmd = { .id = HIBY_BT_CMD_RX_START };

    /* The output is the sender's now, at the sender's rate */
    audio_stop();

    splash(0, ID2P(LANG_BT_RECEIVER_STARTING));
    if (rx_wait_cmd(&cmd) != HIBY_BT_OK)
    {
        splash(HZ * 2, ID2P(LANG_BT_UNAVAILABLE));
        return;
    }

    receiver_screen();

    hiby_bt_rx_audio_stop();
    splash(0, ID2P(LANG_BT_RECEIVER_STOPPING));
    cmd.id = HIBY_BT_CMD_RX_STOP;
    rx_wait_cmd(&cmd);
}

void hiby_bt_receiver(void)
{
#ifdef HAVE_HOST_USB_AUDIO
    if (usb_audio_get_active())
    {
        splash(HZ * 2, ID2P(LANG_USB_DAC_ACTIVE));
        return;
    }
    /* A computer connecting meanwhile doesn't take the output */
    usb_dac_set_blocked(true);
#endif

    receiver_run();

#ifdef HAVE_HOST_USB_AUDIO
    usb_dac_set_blocked(false);
#endif
}

#endif /* HAVE_BT_RECEIVER && !SIMULATOR */
