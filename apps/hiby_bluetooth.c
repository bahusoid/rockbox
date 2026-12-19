/***************************************************************************
 *             __________               __   ___.
 *   Open      \______   \ ____   ____ |  | _\_ |__   _______  ___
 *   Source     |       _//  _ \_/ ___\|  |/ /| __ \ /  _ \  \/  /
 *   Jukebox    |    |   (  <_> )  \___|    < | \_\ (  <_> > <  <
 *   Firmware   |____|_  /\____/ \___  >__|_ \|___  /\____/__/_ \ \
 *                     \/            \/     \/    \/            \/
 *
 * Copyright (C) 2026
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

#include "config.h"
#include "lang.h"
#include "settings.h"
#include "hiby_bluetooth.h"

#if defined(HIBY_LINUX) && !defined(SIMULATOR)


#include <ctype.h>
#include <limits.h>
#include <stdlib.h>
#include <fcntl.h>
#include <stdio.h>
#include <unistd.h>

#include "kernel.h"
#include "audio.h"
#include "action.h"
#include "button-devinput.h"
#include "menu.h"
#include "misc.h"
#include "sound.h"
#include "splash.h"
#include "gui/list.h"
#include "yesno.h"
#include "talk.h"
#include "bt-hiby.h"
#include "settings_list.h"

/* Threading: everything here runs on the UI thread. Anything slow
 * (pairing, connecting, routing audio, codec changes, power scripts) is
 * handed to the Bluetooth manager thread (bt-hiby.c) and waited for with
 * the Rockbox sleep(), so playback keeps going meanwhile. Functions passed
 * to HIBY_BT_CMD_RUN run on that pthread: no Rockbox kernel calls there. */

static bool bt_ctl_run(const char *arg1, const char *arg2, const char *success_str);

#define BT_MAX_DEVICES 32
#define BT_NAME_LEN 80
#define BT_DEVICE_PICK_CANCEL (-1)
#define BT_DEVICE_PICK_SCAN (-2)
#define BT_MAX_CODECS 8
#define BT_CODEC_NAME_LEN 16
#define BOOT_SETTING_FILE ROCKBOX_DIR"/rb_bt_on.txt"
#define BT_SYS_PATH "/sys/class/bluetooth"

const int BT_REMOTE_INPUT_IDX = 4;


struct bt_device
{
    char mac[18];
    char name[BT_NAME_LEN];
    bool paired;
};

struct bt_device_menu_data
{
    struct bt_device *devices;
    int count;
};

struct bt_strlist_data
{
    char (*items)[BT_CODEC_NAME_LEN];
    int count;
};

/* Device last picked in the UI (the route itself lives in bt-hiby.c) */
static char bt_selected_mac[18];
static char bt_selected_name[BT_NAME_LEN];

static bool bt_prepare_stack(bool suspended);
static bool bt_connect_device(const struct bt_device *device);
static void bt_disconnect(void);


bool bt_is_suspended_fast(bool check_boot_file)
{
    return access(BT_SYS_PATH"/hci0", F_OK) != 0 
    && (!check_boot_file || access(PIVOT_ROOT BOOT_SETTING_FILE, F_OK) != 0);
}

/* Run cmd on the Bluetooth manager thread and wait for it here. The
 * caller shows a splash first if it can take a while. */
static int bt_wait_cmd(const struct hiby_bt_cmd *cmd)
{
    int result = HIBY_BT_ERR_BUSY;

    if (!hiby_bt_cmd_start(cmd))
    {
        /* No manager: a plain job can still run right here */
        if (cmd->id == HIBY_BT_CMD_RUN && cmd->fn)
            return cmd->fn(cmd->arg);
        return HIBY_BT_ERR_UNAVAILABLE;
    }

    while (!hiby_bt_cmd_poll(&result))
        sleep(HZ/20);

    return result;
}

static int bt_run_job(int (*fn)(void *arg), void *arg)
{
    struct hiby_bt_cmd cmd = { .id = HIBY_BT_CMD_RUN, .fn = fn, .arg = arg };
    return bt_wait_cmd(&cmd);
}

static void bt_route_local(void)
{
    struct hiby_bt_cmd cmd = { .id = HIBY_BT_CMD_ROUTE_LOCAL };
    bt_wait_cmd(&cmd);
}

/* ---- jobs: run on the manager pthread ---- */

static int bt_job_shell(void *arg)
{
    return hiby_bt_exec((const char *)arg, NULL, 0, 30000) == 0 ?
           HIBY_BT_OK : HIBY_BT_ERR_UNAVAILABLE;
}

static int bt_job_power(void *arg)
{
    char out[256];
    bool on = arg != NULL;

    hiby_bt_exec(on ? "exec bluetoothctl power on" : "exec bluetoothctl power off",
                 out, sizeof(out), 5000);
    return strstr(out, on ? "power on succeeded" : "power off succeeded") ?
           HIBY_BT_OK : HIBY_BT_ERR_UNAVAILABLE;
}

static void bt_suspend(void)
{
    bt_route_local();
    bt_run_job(bt_job_shell, "/usr/bin/bt_suspend");
}

#ifdef HAVE_BT_RECEIVER
#define BT_MENU_ITEMS 4
#else
#define BT_MENU_ITEMS 3
#endif

static int bt_simplelist_ok_cancel(int action, struct gui_synclist *lists)
{
    (void)lists;
    if (action == ACTION_STD_OK)
        return ACTION_STD_CANCEL;
    return action;
}

static int bt_simplelist_ok_cancel_return_action(int action, struct gui_synclist *lists)
{
    if (lists->data)
        *((int*)lists->data) = action;

    if (action == ACTION_STD_CONTEXT)
        return ACTION_STD_OK;
    if (action == ACTION_STD_OK)
        return ACTION_STD_CANCEL;

    return action;
}

static int bt_devicelist_callback(int action, struct gui_synclist *lists)
{
    (void)lists;
    if (action == ACTION_STD_OK)
        return ACTION_STD_CANCEL;
    if (action == ACTION_STD_CONTEXT)
    {
        struct bt_device_menu_data* ctx = lists->data;
        struct bt_device* bt_device = &ctx->devices[lists->selected_item - 1];
        if (bt_device->paired && confirm_delete_yesno(bt_device->name, NULL) == YESNO_YES)
        {
            struct hiby_bt_route route;

            bt_enable();
            hiby_bt_get_route(&route);
            if (route.connected && strcasecmp(route.mac, bt_device->mac) == 0)
                bt_disconnect();

            if (bt_ctl_run("remove", bt_device->mac, "has been removed"))
                bt_device->paired = false;
            return ACTION_REDRAW;
        }
    }

    return action;
}

static const char *bt_action_name_cb(int selected_item, void *data,
    char *buffer, size_t buffer_len)
{
    const char **items = data;
    if (selected_item < 0 || selected_item >= BT_MENU_ITEMS)
    {
        buffer[0] = '\0';
        return buffer;
    }
    snprintf(buffer, buffer_len, "%s", items[selected_item]);
    return buffer;
}

static int bt_action_talk_item(int selected_item, void *data)
{
    const char **items = data;
    (void)items;

    if (selected_item < 0 || selected_item >= BT_MENU_ITEMS)
        return 0;

    switch (selected_item)
    {
        case 0:
            talk_id(LANG_BT_STATUS, false);
            break;
        case 1:
            talk_id(LANG_BT_DEVICES, false);
            break;
        case 2:
            talk_id(LANG_BT_DISCONNECT, false);
            break;
#ifdef HAVE_BT_RECEIVER
        case 3:
            talk_id(LANG_BT_RECEIVER, false);
            break;
#endif
    }

    return 0;
}

static int bt_device_talk_item(int selected_item, void *data)
{
    struct bt_device_menu_data *ctx = data;

    if (selected_item == 0)
    {
        talk_id(LANG_BT_SCAN_FOR_NEW, false);
        return 0;
    }

    if (selected_item < 1 || selected_item > ctx->count)
        return 0;

    talk_spell(ctx->devices[selected_item - 1].name, false);
    return 0;
}

static int bt_strlist_talk_item(int selected_item, void *data)
{
    struct bt_strlist_data *ctx = data;

    if (selected_item < 0 || selected_item >= ctx->count)
        return 0;

    talk_spell(ctx->items[selected_item], false);
    return 0;
}

static int bt_status_talk_item(int selected_item, void *data)
{
    (void)data;

    if (selected_item < 0 || selected_item > 5)
        return 0;

    switch (selected_item)
    {
        case 0:
            talk_id(LANG_BT_BLUETOOTH, false);
            break;
        case 1:
            talk_id(LANG_BT_DEVICE, false);
            break;
        case 2:
            talk_id(LANG_BT_CODEC, false);
            break;
        case 3:
            talk_id(LANG_BT_MAC, false);
            break;
        case 4:
            talk_id(LANG_BT_CONNECTED, false);
            break;
        case 5:
            talk_id(LANG_BT_OUTPUT, false);
            break;
    }

    return 0;
}

static int bt_toggle_talk_item(int selected_item, void *data)
{
    const char **items = data;
    (void)items;

    if (selected_item < 0 || selected_item >= 3)
        return 0;

    switch (selected_item)
    {
        case 0:
            talk_id(LANG_ON, false);
            break;
        case 1:
            talk_id(LANG_OFF, false);
            break;
        case 2:
            talk_id(LANG_BT_SUSPEND, false);
            break;
    }

    return 0;
}

static const char *bt_device_name_cb(int selected_item, void *data,
    char *buffer, size_t buffer_len)
{
    struct bt_device_menu_data *ctx = data;
    if (selected_item == 0)
    {
        snprintf(buffer, buffer_len, "%s", (const char *)str(LANG_BT_SCAN_FOR_NEW));
        return buffer;
    }
    selected_item--;
    if (selected_item < 0 || selected_item >= ctx->count)
    {
        buffer[0] = '\0';
        return buffer;
    }

    snprintf(buffer, buffer_len, "%s%s (%s)",
    ctx->devices[selected_item].paired ? " [P]" : "",
        ctx->devices[selected_item].name,
        ctx->devices[selected_item].mac
        );
    return buffer;
}

static const char *bt_strlist_name_cb(int selected_item, void *data,
    char *buffer, size_t buffer_len)
{
    struct bt_strlist_data *ctx = data;
    if (selected_item < 0 || selected_item >= ctx->count)
    {
        buffer[0] = '\0';
        return buffer;
    }
    snprintf(buffer, buffer_len, "%s", ctx->items[selected_item]);
    return buffer;
}

static void bt_trim(char *s)
{
    size_t len;

    if (!s)
        return;

    len = strlen(s);
    while (len > 0 && (s[len - 1] == '\n' || s[len - 1] == '\r' || isspace((unsigned char)s[len - 1])))
        s[--len] = '\0';
}

static void bt_mac_to_underscore(const char *mac, char *out, size_t out_len)
{
    size_t i, n = 0;

    for (i = 0; mac[i] != '\0' && n + 1 < out_len; i++)
    {
        out[n++] = (mac[i] == ':') ? '_' : mac[i];
    }
    out[n] = '\0';
}

static int bt_add_device_unique_ex(struct bt_device *devices, int count, int max_devices,
    const char *mac, const char *name, bool paired)
{
    int i;

    if (!mac || !mac[0] || count >= max_devices)
        return count;

    for (i = 0; i < count; i++)
    {
        if (!strcasecmp(devices[i].mac, mac))
        {
            if (paired)
                devices[i].paired = true;
            if (name && name[0] &&
                (!devices[i].name[0] || !strcasecmp(devices[i].name, devices[i].mac)))
            {
                snprintf(devices[i].name, sizeof(devices[i].name), "%s", name);
            }
            return count;
        }
    }

    snprintf(devices[count].mac, sizeof(devices[count].mac), "%s", mac);
    if (name && name[0])
        snprintf(devices[count].name, sizeof(devices[count].name), "%s", name);
    else
        snprintf(devices[count].name, sizeof(devices[count].name), "%s", mac);
    devices[count].paired = paired;

    return count + 1;
}

static int bt_device_sort_cmp(const void *a, const void *b)
{
    const struct bt_device *da = a;
    const struct bt_device *db = b;

    if (da->paired != db->paired)
        return da->paired ? -1 : 1;

    return strcasecmp(da->name, db->name);
}

/* Run "bluetoothctl <subcmd> <mac>" and return true if success_str appears in output.
 * Pass NULL for success_str to skip output checking. */
static bool bt_ctl_run(const char *arg1, const char *arg2, const char *success_str)
{
    char cmd[256];
    char out[512];

    snprintf(cmd, sizeof(cmd), "exec bluetoothctl %s %s", arg1, arg2);
    if (hiby_bt_exec(cmd, out, sizeof(out), 10000) < 0)
        return false;
    return !success_str || strstr(out, success_str) != NULL;
}

/* Parse "Device XX:XX:XX:XX:XX:XX Name" lines from a bluetoothctl command. */
static int  bt_parse_ctl_devices(const char *ctl_cmd, struct bt_device *devices,
                                 int count, int max_devices, bool paired)
{
    FILE *fp;
    char line[256];

    fp = popen(ctl_cmd, "r");
    if (!fp)
        return count;

    while (fgets(line, sizeof(line), fp))
    {
        const char *p = line;
        char mac[18] = "";
        char name[BT_NAME_LEN] = "";

        /* Strip leading junk (bluetoothctl can emit color codes / prompts) */
        while (*p && *p != 'D') p++;
        if (strncmp(p, "Device ", 7) != 0)
            continue;

        p += 7;
        if (strlen(p) < 17 || p[2] != ':' || p[5] != ':')
            continue;

        memcpy(mac, p, 17);
        mac[17] = '\0';
        p += 18;
        snprintf(name, sizeof(name), "%s", p);
        bt_trim(name);

        count = bt_add_device_unique_ex(devices, count, max_devices, mac, name, paired);
    }

    pclose(fp);
    return count;
}

/* Load paired devices instantly via bluetoothctl paired-devices. */
static int bt_load_devices_via_bluetoothctl(struct bt_device *devices, int max_devices)
{
    int count = bt_parse_ctl_devices("bluetoothctl paired-devices 2>/dev/null",
                                     devices, 0, max_devices, true);
    count = bt_parse_ctl_devices("bluetoothctl devices 2>/dev/null",
                             devices, count, max_devices, false);
    if (count > 1)
        qsort(devices, count, sizeof(devices[0]), bt_device_sort_cmp);
    return count;
}

static int bt_scan_devices(struct bt_device *devices, int count, int max_devices)
{
    int waited = 0;
    int action;
    FILE *fp;

    fp = popen("bluetoothctl", "w");
    if (!fp)
        return count;

    fprintf(fp, "scan on\n");
    fflush(fp);

    const int timeout = 15;
    while (waited < timeout)
    {
        splashf(0, ID2P(LANG_BT_SCANNING_PROGRESS), waited, timeout);
        action = get_action(CONTEXT_STD, HZ);
        if (action != ACTION_NONE)
            break;
        waited++;
    }

    fprintf(fp, "scan off\n");
    fflush(fp);
    fprintf(fp, "exit\n");
    fflush(fp);
    pclose(fp);

    count = bt_parse_ctl_devices("bluetoothctl devices 2>/dev/null",
                                 devices, count, max_devices, false);
    if (count > 1)
        qsort(devices, count, sizeof(devices[0]), bt_device_sort_cmp);
    return count;
}

static int bt_choose_device(const char *title, struct bt_device *devices, int count, int selection)
{
    struct bt_device_menu_data data;
    struct simplelist_info info;
    int total_count = count + 1;

    if (total_count <= 0)
    {
        splash(HZ, ID2P(LANG_BT_NO_DEVICES));
        return BT_DEVICE_PICK_CANCEL;
    }

    data.devices = devices;
    data.count = count;

    simplelist_info_init(&info, (char *)title, total_count, &data);
    info.get_name = bt_device_name_cb;
    info.get_talk = bt_device_talk_item;
    info.action_callback = bt_devicelist_callback;
    info.selection = selection + 1; /* +1 for the "Scan" entry */
    info.title_icon = Icon_Submenu;

    simplelist_show_list(&info);
    if (info.selection < 0 || info.selection >= total_count)
        return BT_DEVICE_PICK_CANCEL;

    if (info.selection == 0)
        return BT_DEVICE_PICK_SCAN;

    return info.selection - 1;
}

static void bt_set_selected(const struct bt_device *device)
{
    if (device)
    {
        snprintf(bt_selected_mac, sizeof(bt_selected_mac), "%s", device->mac);
        snprintf(bt_selected_name, sizeof(bt_selected_name), "%s", device->name);
    }
    else
    {
        bt_selected_mac[0] = '\0';
        bt_selected_name[0] = '\0';
    }
}

static void bt_build_pcm_path(const char *mac, char *path, size_t path_len)
{
    char mac_u[18];
    bt_mac_to_underscore(mac, mac_u, sizeof(mac_u));
    snprintf(path, path_len, "/org/bluealsa/hci0/dev_%s/a2dpsrc/sink", mac_u);
}

void bt_bluealsa_change_volume(int l, int r, const char* mac)
{
    if (!mac || !mac[0])
        return;

    //With hardware volume, smaller value is used as volume, so keep that in mind
    char pcm_path[96];
    bt_build_pcm_path(mac, pcm_path, sizeof(pcm_path));
    char cmd[256];

    snprintf(cmd, sizeof(cmd), "bluealsa-cli volume '%s' %d %d >/dev/null 2>&1", pcm_path, l, r);
    system(cmd);
}

/* The headset's volume steps (0..127) are coarser or finer than ours
 * depending on where on the scale: take our volume that gives the step
 * closest to it, the way ours is sent. Not sent back if not the same:
 * the headset keeps what it chose. */
void bt_apply_volume(void)
{
    const int min = sound_min(SOUND_VOLUME);
    const int max = MIN(sound_max(SOUND_VOLUME), global_settings.volume_limit);
    const int step = sound_steps(SOUND_VOLUME);
    int want, best = global_status.volume, best_diff = INT_MAX;

    if (!hiby_bt_take_volume(&want) ||
        hiby_bt_volume_step(global_status.volume) == want)
        return;

    for (int v = min; v <= max; v += step)
    {
        int diff = abs(hiby_bt_volume_step(v) - want);
        if (diff < best_diff)
        {
            best_diff = diff;
            best = v;
        }
    }

    if (best != global_status.volume)
    {
        hiby_bt_volume_followed(hiby_bt_volume_step(best));
        global_status.volume = best;
        setvol();
    }
}

#ifdef HAVE_BT_AVRCP_METADATA
/* As the settings menu would: the setting's own callback reshuffles or
 * reloads what's queued up */
void bt_apply_player_settings(void)
{
    const struct settings_list *setting;
    int repeat, shuffle;
    bool changed = false;

    if (!hiby_bt_avrcp_take_request(&repeat, &shuffle))
        return;

    if (shuffle >= 0 && (bool)shuffle != global_settings.playlist_shuffle)
    {
        global_settings.playlist_shuffle = shuffle;
        setting = find_setting(&global_settings.playlist_shuffle);
        if (setting && setting->bool_setting->option_callback)
            setting->bool_setting->option_callback(shuffle);
        changed = true;
    }

    if (repeat >= 0 && repeat != global_settings.repeat_mode)
    {
        global_settings.repeat_mode = repeat;
        setting = find_setting(&global_settings.repeat_mode);
        if (setting && setting->choice_setting->option_callback)
            setting->choice_setting->option_callback(repeat);
        changed = true;
    }

    if (changed)
        settings_save();
}
#endif

bool bt_disable(void)
{
    bt_route_local();
    return bt_run_job(bt_job_power, NULL) == HIBY_BT_OK;
}

void wait_for_bt_init(void)
{
    static bool initialized = false;
    if (initialized)
        return;

    initialized = true;

    while (system("pgrep -f 'bt_init' > /dev/null 2>&1") == 0) 
    {
        splash(HZ/4, ID2P(LANG_BT_INITIALIZING));
    }
}

bool bt_enable(void)
{
    return bt_run_job(bt_job_power, (void *)1) == HIBY_BT_OK;
}

static bool bt_prepare_stack(bool suspended)
{
    if (!suspended && bt_enable())
        return true;

    splash(0, ID2P(LANG_BT_SUSPENDED_RESUMING));
    int result = bt_run_job(bt_job_shell,
        "/usr/bin/bt_suspend ; /usr/bin/bt_resume ; bluetoothctl power on | grep -q 'power on succeeded'");
    int fd = open(BOOT_SETTING_FILE, O_RDWR | O_CREAT | O_TRUNC);
    close(fd);
    if (result == HIBY_BT_OK)
        return true;

    return bt_enable();
}

static void bt_show_status(void);

/* Bluetooth powered on, resuming the stack if it's suspended (asks first) */
static bool bt_ensure_on(void)
{
    wait_for_bt_init();

    bool suspended = bt_is_suspended_fast(false);

    if (suspended || !bt_enable())
    {
        const char *lines[] = {(const char *)str(LANG_BT_IS_SUSPENDED),
                              (const char *)str(LANG_BT_ENABLE_IT)};
        const struct text_message message = {lines, 2};

        if (gui_syncyesno_run(&message, NULL, NULL) != YESNO_YES)
            return false;

        if (!bt_prepare_stack(suspended))
        {
            //try to suspend again to avoid leaving it in a weird state
            bt_suspend();
            splash(HZ * 2, ID2P(LANG_BT_UNAVAILABLE));
            return false;
        }
    }
    return true;
}

static void bt_show_devices(void)
{
    static struct bt_device devices[BT_MAX_DEVICES];
    int count;

    if (!bt_ensure_on())
        return;

    count = bt_load_devices_via_bluetoothctl(devices, BT_MAX_DEVICES);
    int idx = -1;

    while (1)
    {
        idx = bt_choose_device(str(LANG_BT_DEVICES), devices, count, idx);
        if (idx == BT_DEVICE_PICK_SCAN)
        {
            count = bt_scan_devices(devices, count, BT_MAX_DEVICES);
            if (count <= 0)
                splash(HZ, ID2P(LANG_BT_NO_DEVICES_FOUND));
            continue;
        }

        if (idx >= 0 && idx < count)
        {
            if (bt_connect_device(&devices[idx]))
                bt_show_status();
            else
                continue;
        }
        return;
    }
}

/* Returns true once audio is routed to the device */
static bool bt_connect_device(const struct bt_device *device)
{
    struct hiby_bt_cmd cmd = { .id = HIBY_BT_CMD_CONNECT };
    int result;

    if (!device || !device->mac[0])
        return false;

    splash(0, ID2P(LANG_BT_CONNECTING));

    if (!bt_prepare_stack(false))
    {
        splash(HZ * 2, ID2P(LANG_BT_UNAVAILABLE));
        return false;
    }

    splash(0, ID2P(LANG_BT_CONNECTING));

    snprintf(cmd.mac, sizeof(cmd.mac), "%s", device->mac);
    snprintf(cmd.name, sizeof(cmd.name), "%s", device->name);
    cmd.pair = !device->paired;

    result = bt_wait_cmd(&cmd);
    switch (result)
    {
        case HIBY_BT_OK:
            bt_set_selected(device);
            splash(HZ, ID2P(LANG_BT_CONNECTED));
            return true;
        case HIBY_BT_ERR_PAIR:
            splash(HZ * 2, ID2P(LANG_BT_PAIR_FAILED));
            break;
        case HIBY_BT_ERR_ROUTE:
            bt_set_selected(device);
            splash(HZ * 2, ID2P(LANG_BT_CONNECTED_NO_ROUTE));
            break;
        case HIBY_BT_ERR_UNAVAILABLE:
            splash(HZ * 2, ID2P(LANG_BT_UNAVAILABLE));
            break;
        default:
            splash(HZ * 2, ID2P(LANG_BT_CONNECT_FAILED));
            break;
    }

    return false;
}

static void bt_disconnect(void)
{
    struct hiby_bt_cmd cmd = { .id = HIBY_BT_CMD_DISCONNECT };

    splash(0, ID2P(LANG_BT_DISCONNECTING));
    bt_wait_cmd(&cmd);
    splash(HZ/4, ID2P(LANG_BT_DISCONNECTED));
}

static bool bt_is_enabled(void)
{
    FILE *fp;

    fp = popen("bluetoothctl show 2>/dev/null | grep -q 'Powered: yes'", "r");
    //fp = popen("bt-adapter -i 2>/dev/null | grep 'Powered: 1'", "r");

    if (fp && pclose(fp) == 0)
    {
        return true;
    }
    //splash(0, ID2P(LANG_BT_NOT_ENABLED));
    return false;
}

static int bt_get_available_codecs(const char *mac,
                                   char codecs[][BT_CODEC_NAME_LEN],
                                   int max_codecs)
{
    char pcm_path[96];
    char cmd[256];
    char line[256];
    FILE *fp;
    int count = 0;

    if (!mac || !*mac)
        return 0;

    bt_build_pcm_path(mac, pcm_path, sizeof(pcm_path));
    snprintf(cmd, sizeof(cmd), "bluealsa-cli codec '%s' 2>/dev/null", pcm_path);
    fp = popen(cmd, "r");
    if (!fp)
        return 0;
/*
    Available codecs: SBC AAC
    Selected codec: AAC
*/
    while (fgets(line, sizeof(line), fp))
    {
        if (strncmp(line, "Available codecs:", 17) == 0)
        {
            char *p = line + 17;
            while (*p && count < max_codecs)
            {
                int i = 0;
                while (*p == ' ' || *p == '\t') p++;
                if (*p == '\0' || *p == '\n' || *p == '\r') break;
                while (*p && *p != ' ' && *p != '\t' &&
                       *p != '\n' && *p != '\r' &&
                       i < BT_CODEC_NAME_LEN - 1)
                    codecs[count][i++] = *p++;
                codecs[count][i] = '\0';
                if (i > 0)
                    count++;
            }
            break;
        }
    }

    pclose(fp);
    return count;
}

static void bt_show_codec_picker(const char *mac)
{
    static char codecs[BT_MAX_CODECS][BT_CODEC_NAME_LEN];
    struct bt_strlist_data data;
    struct simplelist_info info;
    int count;

    count = bt_get_available_codecs(mac, codecs, BT_MAX_CODECS);
    if (count <= 0)
    {
        splash(HZ, ID2P(LANG_BT_NO_CODECS));
        return;
    }

    data.items = codecs;
    data.count = count;

    simplelist_info_init(&info, str(LANG_BT_SELECT_CODEC), count, &data);
    info.get_name = bt_strlist_name_cb;
    info.get_talk = bt_strlist_talk_item;
    info.action_callback = bt_simplelist_ok_cancel;
    info.selection = -1;
    info.title_icon = Icon_Submenu;

    simplelist_show_list(&info);

    if (info.selection >= 0 && info.selection < count)
    {
        struct hiby_bt_cmd cmd = { .id = HIBY_BT_CMD_SET_CODEC };

        snprintf(cmd.codec, sizeof(cmd.codec), "%s", codecs[info.selection]);
        splash(0, ID2P(LANG_BT_CONNECTING));
        if (bt_wait_cmd(&cmd) != HIBY_BT_OK)
            splash(HZ, ID2P(LANG_BT_CODEC_CHANGE_FAILED));
    }
}

static void bt_show_status(void)
{
    struct simplelist_info info;
    struct hiby_bt_route route;
    bool bt_on = false;
    int sel;

    bool suspended = bt_is_suspended_fast(true);
    if (!suspended)
    {
        wait_for_bt_init();
        suspended = bt_is_suspended_fast(false);
        bt_on = !suspended && bt_is_enabled();
    }
    while (1)
    {
        hiby_bt_get_route(&route);
        bool bt_connected = bt_on && route.connected;
        if (bt_connected)
        {
            snprintf(bt_selected_mac, sizeof(bt_selected_mac), "%s", route.mac);
            if (route.name[0])
                snprintf(bt_selected_name, sizeof(bt_selected_name), "%s", route.name);
        }

        int line_idx = 0;
        int bt_toggle_line;
        int codec_line = -1;
        int device_line = -1;
        int executed_action = -1;

        simplelist_info_init(&info, (char *)str(LANG_BT_STATUS), 0, &executed_action);
        info.action_callback = bt_simplelist_ok_cancel_return_action;
        info.get_talk = bt_status_talk_item;
        info.selection = -1;
        simplelist_reset_lines();

        simplelist_addline("%s: %s", (const char *)str(LANG_BT_BLUETOOTH),
                         bt_on ? (const char *)str(LANG_BT_ENABLED) :
                         (suspended ? (const char *)str(LANG_BT_SUSPENDED) : (const char *)str(LANG_BT_DISABLED)));
        bt_toggle_line = line_idx++;

        if (bt_selected_mac[0])
        {
            simplelist_addline("%s: %s", (const char *)str(LANG_BT_DEVICE),
                             bt_selected_name[0] ? bt_selected_name : (const char *)str(LANG_BT_BLUETOOTH));
            device_line = line_idx++;

            if (bt_connected)
            {
                simplelist_addline("%s: %s", (const char *)str(LANG_BT_CODEC),
                       route.codec[0] ? route.codec : (const char *)str(LANG_UNKNOWN));
                codec_line = line_idx++;
            }
            simplelist_addline("%s: %s", str(LANG_BT_MAC), bt_selected_mac);
            line_idx++;
            simplelist_addline("%s: %s", (const char *)str(LANG_BT_CONNECTED),
                               bt_connected ? (const char *)str(LANG_SET_BOOL_YES) : (const char *)str(LANG_SET_BOOL_NO));
            line_idx++;

        }
        else
        {
            simplelist_addline("%s: %s", (const char *)str(LANG_BT_DEVICE), (const char *)str(LANG_BT_LOCAL));
            line_idx++;
        }

        simplelist_addline("%s: %s", (const char *)str(LANG_BT_OUTPUT),
                           route.connected ? (const char *)str(LANG_BT_BLUETOOTH) :
                                             (const char *)str(LANG_BT_LOCAL));
        line_idx++;

        info.count = simplelist_get_line_count();
        simplelist_show_list(&info);

        sel = info.selection;
        if (sel < 0)
            break;

        if (sel == bt_toggle_line)
        {
            const char *toggle_items[] = {(const char *)str(LANG_ON),
                                        (const char *)str(LANG_OFF),
                                        (const char *)str(LANG_BT_SUSPEND)};
            struct simplelist_info t_info;
            simplelist_info_init(&t_info, (char *)str(LANG_BT_BLUETOOTH), 3, (void *)toggle_items);
            t_info.get_name = bt_action_name_cb;
            t_info.get_talk = bt_toggle_talk_item;
            t_info.action_callback = bt_simplelist_ok_cancel;
            t_info.selection = -1;
            simplelist_show_list(&t_info);
            bool suspend = t_info.selection == 2; 

            if (t_info.selection == 0)
            {
                bt_on = bt_prepare_stack(suspended);
            }
            else if (t_info.selection > 0)
            {
                //button_remove_input_device(BT_REMOTE_INPUT_IDX);
                if (suspend)
                {
                    bt_suspend();
                    remove(BOOT_SETTING_FILE);
                }
                else
                {
                    bt_disable();
                }
                
                bt_on = false;
            }
            suspended = !bt_on && suspend;
        }
        else if (sel == codec_line && route.connected)
        {
            bt_show_codec_picker(route.mac);
        }
        else if (sel == device_line && bt_on && bt_selected_mac[0])
        {
            if (bt_connected && executed_action == ACTION_STD_CONTEXT)
            {
                bt_disconnect();
                continue;
            }
            struct bt_device device;
            strcpy(device.mac, bt_selected_mac);
            strcpy(device.name, bt_selected_name);
            device.paired = true;
            bt_connect_device(&device);
        }
        /* other lines: just re-show status */
    }
}

int hiby_bluetooth_menu(void)
{
    const char *action_items[] =
    {
        (const char *)str(LANG_BT_STATUS),
        (const char *)str(LANG_BT_DEVICES),
        (const char *)str(LANG_BT_DISCONNECT),
#ifdef HAVE_BT_RECEIVER
        (const char *)str(LANG_BT_RECEIVER),
#endif
    };

    int action = -1;

    while (true)
    {
        struct simplelist_info info;

        simplelist_info_init(&info, (char *)str(LANG_BT_BLUETOOTH),
            (int)(sizeof(action_items) / sizeof(action_items[0])),
            (void *)action_items);
        info.get_name = bt_action_name_cb;
        info.get_talk = bt_action_talk_item;
        info.action_callback = bt_simplelist_ok_cancel;
        info.selection = -1;
        info.title_icon = Icon_Submenu;

        simplelist_show_list(&info);
        action = info.selection;
        if (action < 0)
            break;

        switch (action)
        {
            case 0:
                bt_show_status();
                break;
            case 1:
                bt_show_devices();
                break;
            case 2:
                bt_disconnect();
                break;
#ifdef HAVE_BT_RECEIVER
            case 3:
                if (bt_ensure_on())
                    hiby_bt_receiver();
                break;
#endif
            default:
                break;
        }
    }
    return 0;
}

#endif /* HIBY_LINUX */
