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

/* Bluetooth manager thread, see bt-hiby.h.
 *
 * Everything below the "Rockbox side" section runs on the manager pthread
 * (or on whichever thread calls hiby_bt_exec()). It must not call into the
 * Rockbox kernel: no sleep(), yield(), queue_*(), splash... Use usleep()
 * and poll() for waiting. The only ways out to Rockbox are the pending
 * event the button tick picks up and the command result the UI polls.
 *
 * Event source: "bluealsa-cli monitor" prints one line per D-Bus signal:
 *   PCMAdded /org/bluealsa/hci0/dev_XX_XX_XX_XX_XX_XX/a2dpsrc/sink
 *   PCMRemoved /org/bluealsa/hci0/dev_XX_XX_XX_XX_XX_XX/a2dpsrc/sink
 *   ServiceRunning org.bluealsa / ServiceStopped org.bluealsa
 * so an A2DP sink is routed exactly when BlueALSA can serve it, instead of
 * guessing from (too early) uevents. The manager sleeps in poll() between
 * events: no periodic wakeups. */

#include "config.h"

#include <ctype.h>
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <pthread.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <time.h>
#include <unistd.h>
#include <sys/prctl.h>
#include <sys/types.h>
#include <sys/wait.h>

#include "kernel.h" /* SYS_BT_* event ids only */
#include "pcm.h"
#include "pcm-alsa.h"
#include "pcm-alsa-hiby.h"
#include "bt-bus-hiby.h"
#include "bt-hiby.h"
#ifdef HAVE_BT_RECEIVER
#include "bt-rx-hiby.h"
#endif

#define BT_ROUTE_OPEN_TIMEOUT_MS  8000
#define BT_QUERY_TIMEOUT_MS       3000
#define BT_ROUTE_RETRIES          3
#define BT_LOST_RETRIES           2

/* ---- shared state ---- */

static pthread_mutex_t st_mtx = PTHREAD_MUTEX_INITIALIZER;
static struct hiby_bt_route route;              /* st_mtx */

enum cmd_state { CMD_IDLE, CMD_PENDING, CMD_RUNNING, CMD_DONE };
static struct hiby_bt_cmd cmd_slot;             /* st_mtx */
static enum cmd_state cmd_state = CMD_IDLE;     /* st_mtx */
static int cmd_result;                          /* st_mtx */

static int wake_pipe[2] = { -1, -1 };
static volatile int output_lost = 0;            /* atomic */
static volatile long pending_event = 0;         /* atomic */
static volatile int vol_want;
static volatile int vol_changed;                /* atomic */
static bool started = false;

/* ---- manager thread private ---- */

static pid_t mon_pid = -1;
static int mon_fd = -1;
static char mon_buf[512];
static size_t mon_len = 0;
static long long mon_started_at = 0;
static long long mon_restart_at = 0;
static int mon_backoff_ms = 1000;

static long long reconcile_at = 0;
static int route_failures = 0;
static int lost_retries = 0;

static long long now_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (long long)ts.tv_sec * 1000 + ts.tv_nsec / 1000000;
}

void hiby_bt_wake(void)
{
    if (wake_pipe[1] >= 0)
    {
        char c = 1;
        ssize_t r = write(wake_pipe[1], &c, 1); /* full pipe = already awake */
        (void)r;
    }
}

static void post_event(long ev)
{
    __sync_lock_test_and_set(&pending_event, ev);
}

/* ---- child processes ---- */

/* Children are started with vfork(), not fork(): the device has ~56 MB of
 * RAM, no swap and heuristic overcommit, and a fork() has to account for a
 * copy of all of Rockbox's private memory (the audio buffer, every
 * thread's stack...). With a couple of Bluetooth threads up that is more
 * than the device has, and fork() fails with ENOMEM. vfork() shares the
 * memory until exec, so there's nothing to account for.
 *
 * In the child, between vfork() and exec(): plain syscalls only, no
 * return from the function that called vfork(). The child gets its own
 * fd table and signal handlers, so closing and resetting them is fine. */
static void child_setup(int out_fd)
{
    sigset_t set;
    int nul = open("/dev/null", O_RDWR);
    long maxfd = sysconf(_SC_OPEN_MAX);

    if (nul >= 0)
    {
        dup2(nul, 0);
        dup2(nul, 2);
    }
    dup2(out_fd >= 0 ? out_fd : nul, 1);

    /* Don't leak our descriptors (audio files, ALSA devices, BlueALSA
     * FIFOs...) into long running helpers */
    if (maxfd < 0 || maxfd > 4096)
        maxfd = 4096;
    for (int fd = 3; fd < maxfd; fd++)
        close(fd);

    sigemptyset(&set);
    sigprocmask(SIG_SETMASK, &set, NULL);
    signal(SIGPIPE, SIG_DFL);
}

static int wait_child(pid_t pid, long long deadline)
{
    int status;

    for (;;)
    {
        pid_t r = waitpid(pid, &status, WNOHANG);
        if (r == pid)
            break;
        if (r < 0 && errno != EINTR)
            return -1;
        if (deadline && now_ms() >= deadline)
        {
            kill(pid, SIGKILL);
            while (waitpid(pid, &status, 0) < 0 && errno == EINTR);
            return -1;
        }
        usleep(10000);
    }

    if (WIFEXITED(status))
        return WEXITSTATUS(status);
    return -1;
}

/* Done when the shell exits, not at EOF of its output: a script may leave
 * daemons running in the background (bt_resume starts bluetoothd, bluealsa,
 * brcm_patchram_plus...) and they inherit its stdout. For the same reason
 * only the shell is ever killed on timeout, never its process group. */
int hiby_bt_exec(const char *cmd, char *out, size_t out_len, int timeout_ms)
{
    long long deadline = now_ms() + timeout_ms;
    bool capture = out && out_len > 1;
    size_t len = 0;
    int status = -1;
    int p[2] = { -1, -1 };
    pid_t pid;

    if (out && out_len)
        out[0] = '\0';

    if (capture && pipe(p) < 0)
        return -1;

    pid = vfork();
    if (pid < 0)
    {
        if (capture)
        {
            close(p[0]);
            close(p[1]);
        }
        return -1;
    }

    if (pid == 0)
    {
        child_setup(capture ? p[1] : -1);
        execl("/bin/sh", "sh", "-c", cmd, (char *)NULL);
        _exit(127);
    }

    if (capture)
    {
        close(p[1]);
        fcntl(p[0], F_SETFL, fcntl(p[0], F_GETFL) | O_NONBLOCK);
    }

    for (;;)
    {
        bool exited;
        pid_t r = waitpid(pid, &status, WNOHANG);

        if (r < 0 && errno == EINTR)
            continue;
        exited = r == pid || r < 0;

        /* Take what output there is (also the rest once it exited) */
        while (capture)
        {
            char buf[256];
            ssize_t n = read(p[0], buf, sizeof(buf));

            if (n < 0 && errno == EINTR)
                continue;
            if (n <= 0)
                break;
            if (len + 1 < out_len)
            {
                size_t copy = MIN((size_t)n, out_len - 1 - len);
                memcpy(out + len, buf, copy);
                len += copy;
                out[len] = '\0';
            }
        }

        if (exited)
        {
            if (r < 0)
                status = -1;
            break;
        }

        if (now_ms() >= deadline)
        {
            kill(pid, SIGKILL);
            while (waitpid(pid, NULL, 0) < 0 && errno == EINTR);
            status = -1;
            break;
        }

        if (capture)
        {
            struct pollfd pfd = { .fd = p[0], .events = POLLIN };
            poll(&pfd, 1, 20);
        }
        else
        {
            usleep(20000);
        }
    }

    if (capture)
        close(p[0]);

    if (status != -1 && WIFEXITED(status))
        return WEXITSTATUS(status);
    return -1;
}

/* ---- helpers ---- */

static bool mac_valid(const char *mac)
{
    if (!mac || strlen(mac) != 17)
        return false;

    for (int i = 0; i < 17; i++)
    {
        if ((i % 3) == 2 ? mac[i] != ':' : !isxdigit((unsigned char)mac[i]))
            return false;
    }
    return true;
}

static bool mac_eq(const char *a, const char *b)
{
    return a && b && !strcasecmp(a, b);
}

#define PCM_SINK    "/a2dpsrc/sink"     /* a headset we play to */
#define PCM_SOURCE  "/a2dpsnk/source"   /* a sender playing to us */

/* "/org/bluealsa/hci0/dev_XX_XX_XX_XX_XX_XX/<kind>" -> "XX:XX:..." */
static bool pcm_path_mac(const char *path, const char *kind, char *mac)
{
    const char *p;

    if (!strstr(path, kind))
        return false;

    p = strstr(path, "/dev_");
    if (!p || strlen(p) < 5 + 17)
        return false;

    p += 5;
    for (int i = 0; i < 17; i++)
    {
        char c = p[i];
        mac[i] = (c == '_') ? ':' : (char)toupper((unsigned char)c);
    }
    mac[17] = '\0';

    return mac_valid(mac);
}

static bool sink_path_mac(const char *path, char *mac)
{
    return pcm_path_mac(path, PCM_SINK, mac);
}

static void sink_pcm_path(const char *mac, char *path, size_t len)
{
    char mac_u[HIBY_BT_MAC_LEN];

    for (int i = 0; i < HIBY_BT_MAC_LEN; i++)
        mac_u[i] = mac[i] == ':' ? '_' : mac[i];

    snprintf(path, len, "/org/bluealsa/hci0/dev_%s/a2dpsrc/sink", mac_u);
}

static char *trim(char *s)
{
    size_t len;

    while (*s == ' ' || *s == '\t')
        s++;

    len = strlen(s);
    while (len > 0 && isspace((unsigned char)s[len - 1]))
        s[--len] = '\0';

    return s;
}

/* A process by its name (/proc/<pid>/comm), -1 if none */
pid_t hiby_bt_find_pid(const char *comm)
{
    DIR *d = opendir("/proc");
    struct dirent *e;
    pid_t pid = -1;

    if (!d)
        return -1;

    while (pid < 0 && (e = readdir(d)) != NULL)
    {
        char path[64], name[32];
        int fd;
        ssize_t n;

        if (!isdigit((unsigned char)e->d_name[0]))
            continue;

        snprintf(path, sizeof(path), "/proc/%.16s/comm", e->d_name);
        fd = open(path, O_RDONLY | O_CLOEXEC);
        if (fd < 0)
            continue;
        n = read(fd, name, sizeof(name) - 1);
        close(fd);
        if (n <= 0)
            continue;
        name[n] = '\0';
        if (!strcmp(trim(name), comm))
            pid = atoi(e->d_name);
    }

    closedir(d);
    return pid;
}

/* Value of the first "<key> value" line of text */
static bool find_value(char *text, const char *key, char *dst, size_t len)
{
    size_t klen = strlen(key);
    char *save = NULL;

    for (char *line = strtok_r(text, "\n", &save); line;
         line = strtok_r(NULL, "\n", &save))
    {
        line = trim(line);
        if (!strncmp(line, key, klen))
        {
            snprintf(dst, len, "%s", trim(line + klen));
            return true;
        }
    }
    return false;
}

/* PCMs of one kind BlueALSA currently serves */
static int list_pcms(const char *kind, char macs[][HIBY_BT_MAC_LEN], int max)
{
    char out[2048];
    char *save = NULL;
    int count = 0;

    if (hiby_bt_exec("exec bluealsa-cli list-pcms", out, sizeof(out),
                     BT_QUERY_TIMEOUT_MS) != 0)
        return 0;

    for (char *line = strtok_r(out, "\n", &save); line && count < max;
         line = strtok_r(NULL, "\n", &save))
    {
        if (pcm_path_mac(line, kind, macs[count]))
            count++;
    }

    return count;
}

/* A2DP sinks BlueALSA currently serves */
static int list_sinks(char macs[][HIBY_BT_MAC_LEN], int max)
{
    return list_pcms(PCM_SINK, macs, max);
}

static bool sink_present(const char *mac)
{
    char macs[4][HIBY_BT_MAC_LEN];
    int count = list_sinks(macs, 4);

    for (int i = 0; i < count; i++)
        if (mac_eq(macs[i], mac))
            return true;

    return false;
}

static bool ctl_run(const char *args, const char *success, int timeout_ms)
{
    char cmd[128];
    char out[1024];

    snprintf(cmd, sizeof(cmd), "exec bluetoothctl %s", args);
    if (hiby_bt_exec(cmd, out, sizeof(out), timeout_ms) < 0)
        return false;

    return !success || strstr(out, success) != NULL;
}

static void fetch_codec(const char *mac, char *codec, size_t len)
{
    char path[96];
    char cmd[160];
    char out[1024];

    sink_pcm_path(mac, path, sizeof(path));
    snprintf(cmd, sizeof(cmd), "exec bluealsa-cli info '%s'", path);

    if (hiby_bt_exec(cmd, out, sizeof(out), BT_QUERY_TIMEOUT_MS) == 0)
        find_value(out, "Selected codec:", codec, len);
}

static void fetch_name(const char *mac, char *name, size_t len)
{
    char cmd[64];
    char out[2048];

    snprintf(cmd, sizeof(cmd), "exec bluetoothctl info %s", mac);
    if (hiby_bt_exec(cmd, out, sizeof(out), BT_QUERY_TIMEOUT_MS) == 0)
        find_value(out, "Name:", name, len);
}

static void schedule_reconcile(int delay_ms)
{
    long long at = now_ms() + delay_ms;

    if (!reconcile_at || at < reconcile_at)
        reconcile_at = at;
}

static bool route_connected(char *mac)
{
    bool connected;

    pthread_mutex_lock(&st_mtx);
    connected = route.connected;
    if (mac)
        snprintf(mac, HIBY_BT_MAC_LEN, "%s", route.mac);
    pthread_mutex_unlock(&st_mtx);

    return connected;
}

/* ---- routing ---- */

static bool route_to_sink(const char *mac, const char *known_name)
{
    char dev[64];
    char name[HIBY_BT_NAME_LEN] = "";
    char codec[HIBY_BT_CODEC_LEN] = "";

    snprintf(dev, sizeof(dev), "bluealsa:DEV=%s,PROFILE=a2dp", mac);

#ifdef HAVE_BT_AVRCP_METADATA
    /* The sink may ask for the track as soon as it's connected */
    hiby_bt_avrcp_work(true);
#endif

    /* Opens and sets up the sink while the current output keeps playing,
     * so the connection is complete before anything is played on it. */
    if (pcm_alsa_route_hotplug(dev, BT_ROUTE_OPEN_TIMEOUT_MS) < 0)
    {
        /* The sink can show up a little before it can be opened */
        if (++route_failures < BT_ROUTE_RETRIES)
            schedule_reconcile(1500);
        return false;
    }
    route_failures = 0;

    hiby_pcm_set_bt_mac(mac);

    pthread_mutex_lock(&st_mtx);
    if (!mac_eq(route.mac, mac))
        route.name[0] = '\0';
    route.connected = true;
    snprintf(route.mac, sizeof(route.mac), "%s", mac);
    if (known_name && known_name[0])
        snprintf(route.name, sizeof(route.name), "%s", known_name);
    route.codec[0] = '\0';
    pthread_mutex_unlock(&st_mtx);

    post_event(SYS_BT_PLUGGED);

    /* Details for the UI, after the fact */
    fetch_codec(mac, codec, sizeof(codec));
    if (!known_name || !known_name[0])
        fetch_name(mac, name, sizeof(name));

    pthread_mutex_lock(&st_mtx);
    if (route.connected && mac_eq(route.mac, mac))
    {
        snprintf(route.codec, sizeof(route.codec), "%s", codec);
        if (name[0])
            snprintf(route.name, sizeof(route.name), "%s", name);
    }
    pthread_mutex_unlock(&st_mtx);

    return true;
}

/* unexpected: the sink went away on its own, ask Rockbox to pause */
static void route_to_local(bool unexpected)
{
    bool was_connected;

    pcm_alsa_route_local(unexpected);
    hiby_pcm_set_bt_mac(NULL);

    pthread_mutex_lock(&st_mtx);
    was_connected = route.connected;
    route.connected = false;
    route.codec[0] = '\0';
    pthread_mutex_unlock(&st_mtx);

    if (was_connected && unexpected)
        post_event(SYS_BT_UNPLUGGED);
}

/* Bring the route in line with what BlueALSA serves */
static void reconcile(void)
{
    char macs[4][HIBY_BT_MAC_LEN];
    char cur[HIBY_BT_MAC_LEN];
    int count;

#ifdef HAVE_BT_RECEIVER
    if (bt_rx_mgr_active())
    {
        count = list_pcms(PCM_SOURCE, macs, 4);
        bt_rx_mgr_sync_pcms(macs, count);
    }
#endif

    count = list_sinks(macs, 4);
    if (route_connected(cur))
    {
        for (int i = 0; i < count; i++)
            if (mac_eq(macs[i], cur))
                return;
        route_to_local(true);
    }
    else if (count > 0)
    {
        route_to_sink(macs[0], NULL);
    }
}

static void on_output_lost(void)
{
    char cur[HIBY_BT_MAC_LEN];

    if (!route_connected(cur))
    {
        pcm_alsa_route_local(true); /* just let go of the dead output */
        return;
    }

    route_to_local(true);

    /* A glitch rather than a disconnect? Try again if it's still there. */
    if (lost_retries++ < BT_LOST_RETRIES)
        schedule_reconcile(2000);
}

static void on_monitor_line(char *line)
{
    char mac[HIBY_BT_MAC_LEN];
    char cur[HIBY_BT_MAC_LEN];

#ifdef HAVE_BT_RECEIVER
    if (bt_rx_mgr_active())
    {
        if (!strncmp(line, "PCMAdded ", 9) && pcm_path_mac(line + 9, PCM_SOURCE, mac))
        {
            bt_rx_mgr_pcm_added(mac);
            return;
        }
        if (!strncmp(line, "PCMRemoved ", 11) && pcm_path_mac(line + 11, PCM_SOURCE, mac))
        {
            bt_rx_mgr_pcm_removed(mac);
            return;
        }
        if (!strncmp(line, "ServiceStopped", 14))
            bt_rx_mgr_sync_pcms(NULL, 0);
    }
#endif

    if (!strncmp(line, "PCMAdded ", 9))
    {
        if (!sink_path_mac(line + 9, mac))
            return;
        lost_retries = 0;
        route_failures = 0;
        if (!route_connected(NULL))
            route_to_sink(mac, NULL);
    }
    else if (!strncmp(line, "PCMRemoved ", 11))
    {
        if (!sink_path_mac(line + 11, mac))
            return;
        /* Check: the event may be stale (e.g. a codec switch we did) */
        if (route_connected(cur) && mac_eq(cur, mac) && !sink_present(mac))
            route_to_local(true);
    }
    else if (!strncmp(line, "ServiceStopped", 14))
    {
        if (route_connected(NULL))
            route_to_local(true);
    }
    else if (!strncmp(line, "ServiceRunning", 14))
    {
        schedule_reconcile(500);
    }
}

/* ---- bluealsa-cli monitor ---- */

static void monitor_stop(void)
{
    hiby_bt_kill(mon_pid, mon_fd);
    mon_fd = -1;
    mon_pid = -1;
    mon_len = 0;
}

pid_t hiby_bt_spawn(char *const argv[], int *out_fd)
{
    int p[2];
    pid_t pid;

    if (pipe(p) < 0)
        return -1;

    pid = vfork();
    if (pid < 0)
    {
        close(p[0]);
        close(p[1]);
        return -1;
    }

    if (pid == 0)
    {
        prctl(PR_SET_PDEATHSIG, SIGTERM);
        child_setup(p[1]);
        execvp(argv[0], argv);
        _exit(127);
    }

    close(p[1]);
    fcntl(p[0], F_SETFL, fcntl(p[0], F_GETFL) | O_NONBLOCK);
    fcntl(p[0], F_SETFD, FD_CLOEXEC);

    *out_fd = p[0];
    return pid;
}

void hiby_bt_kill(pid_t pid, int fd)
{
    if (fd >= 0)
        close(fd);

    if (pid > 0)
    {
        kill(pid, SIGTERM);
        wait_child(pid, now_ms() + 500);
    }
}

static void monitor_start(void)
{
    static char *const argv[] = { "bluealsa-cli", "monitor", NULL };
    int fd;
    pid_t pid;

    mon_restart_at = 0;

    pid = hiby_bt_spawn(argv, &fd);
    if (pid < 0)
        goto retry;

    mon_fd = fd;
    mon_pid = pid;
    mon_len = 0;
    mon_started_at = now_ms();

    /* Whatever happened while nobody was listening */
    schedule_reconcile(0);
    return;

retry:
    mon_restart_at = now_ms() + mon_backoff_ms;
}

static void monitor_died(void)
{
    /* Ran fine for a while: restart quickly, else back off */
    if (now_ms() - mon_started_at > 30000)
        mon_backoff_ms = 1000;
    else
        mon_backoff_ms = MIN(mon_backoff_ms * 2, 60000);

    monitor_stop();
    mon_restart_at = now_ms() + mon_backoff_ms;
}

static void monitor_read(void)
{
    for (;;)
    {
        ssize_t n = read(mon_fd, mon_buf + mon_len, sizeof(mon_buf) - 1 - mon_len);

        if (n < 0)
        {
            if (errno == EINTR)
                continue;
            if (errno != EAGAIN)
                monitor_died();
            return;
        }

        if (n == 0)
        {
            monitor_died();
            return;
        }

        mon_len += n;
        mon_buf[mon_len] = '\0';

        char *start = mon_buf;
        char *nl;
        while ((nl = strchr(start, '\n')) != NULL)
        {
            *nl = '\0';
            on_monitor_line(trim(start));
            start = nl + 1;
        }

        mon_len = strlen(start);
        if (mon_len >= sizeof(mon_buf) - 1)
            mon_len = 0; /* overlong line, drop it */
        else
            memmove(mon_buf, start, mon_len + 1);
    }
}

/* ---- commands ---- */

static int cmd_connect(const struct hiby_bt_cmd *c)
{
    char cur[HIBY_BT_MAC_LEN];
    char args[64];

    if (!mac_valid(c->mac))
        return HIBY_BT_ERR_CONNECT;

    lost_retries = 0;
    route_failures = 0;

    if (route_connected(cur))
    {
        if (mac_eq(cur, c->mac))
            return HIBY_BT_OK;

        /* One device at a time */
        route_to_local(false);
        snprintf(args, sizeof(args), "disconnect %s", cur);
        ctl_run(args, NULL, 10000);
    }

    if (!ctl_run("power on", "succeeded", 5000))
        return HIBY_BT_ERR_UNAVAILABLE;

    if (c->pair)
    {
        snprintf(args, sizeof(args), "trust %s", c->mac);
        ctl_run(args, NULL, 5000);
        snprintf(args, sizeof(args), "pair %s", c->mac);
        if (!ctl_run(args, "Pairing successful", 30000))
            return HIBY_BT_ERR_PAIR;
    }

    snprintf(args, sizeof(args), "connect %s", c->mac);
    if (!ctl_run(args, "Connection successful", 20000))
    {
        /* May have lost a race with the system's own auto-connection */
        usleep(500000);
        if (!sink_present(c->mac))
            return HIBY_BT_ERR_CONNECT;
    }

    /* The A2DP sink shows up shortly after the connection */
    for (int i = 0; i < 30 && !sink_present(c->mac); i++)
        usleep(200000);

    return route_to_sink(c->mac, c->name) ? HIBY_BT_OK : HIBY_BT_ERR_ROUTE;
}

static int cmd_disconnect(void)
{
    char mac[HIBY_BT_MAC_LEN] = "";
    char macs[1][HIBY_BT_MAC_LEN];
    char args[64];

    if (!route_connected(mac) && list_sinks(macs, 1) > 0)
        snprintf(mac, sizeof(mac), "%s", macs[0]);

    route_to_local(false);

    if (mac_valid(mac))
    {
        snprintf(args, sizeof(args), "disconnect %s", mac);
        ctl_run(args, NULL, 10000);
    }

    return HIBY_BT_OK;
}

static int cmd_set_codec(const struct hiby_bt_cmd *c)
{
    char mac[HIBY_BT_MAC_LEN];
    char path[96];
    char cmd[160];
    bool ok;

    if (!route_connected(mac) || !c->codec[0])
        return HIBY_BT_ERR_ROUTE;

    /* BlueALSA drops its client when the codec changes: close our side
     * first. Playback just waits meanwhile rather than going local. */
    pcm_alsa_route_hold();

    sink_pcm_path(mac, path, sizeof(path));
    snprintf(cmd, sizeof(cmd), "exec bluealsa-cli codec '%s' %s", path, c->codec);
    ok = hiby_bt_exec(cmd, NULL, 0, 10000) == 0;

    for (int i = 0; i < 2; i++)
    {
        if (route_to_sink(mac, NULL))
            return ok ? HIBY_BT_OK : HIBY_BT_ERR_CODEC;
        usleep(500000);
    }

    route_to_local(true);
    return HIBY_BT_ERR_ROUTE;
}

static void run_command(void)
{
    struct hiby_bt_cmd c;
    int result;

    pthread_mutex_lock(&st_mtx);
    if (cmd_state != CMD_PENDING)
    {
        pthread_mutex_unlock(&st_mtx);
        return;
    }
    c = cmd_slot;
    cmd_state = CMD_RUNNING;
    pthread_mutex_unlock(&st_mtx);

    switch (c.id)
    {
        case HIBY_BT_CMD_CONNECT:
            result = cmd_connect(&c);
            break;
        case HIBY_BT_CMD_DISCONNECT:
            result = cmd_disconnect();
            break;
        case HIBY_BT_CMD_SET_CODEC:
            result = cmd_set_codec(&c);
            break;
        case HIBY_BT_CMD_ROUTE_LOCAL:
            route_to_local(false);
            result = HIBY_BT_OK;
            break;
        case HIBY_BT_CMD_RUN:
            result = c.fn ? c.fn(c.arg) : HIBY_BT_OK;
            break;
#ifdef HAVE_BT_RECEIVER
        case HIBY_BT_CMD_RX_START:
            /* Sink only from now on: a headset can't stay */
            route_to_local(false);
            result = bt_rx_mgr_start();
            break;
        case HIBY_BT_CMD_RX_STOP:
            bt_rx_mgr_stop();
            result = HIBY_BT_OK;
            break;
#endif
        default:
            result = HIBY_BT_ERR_UNAVAILABLE;
            break;
    }

    pthread_mutex_lock(&st_mtx);
    cmd_result = result;
    cmd_state = CMD_DONE;
    pthread_mutex_unlock(&st_mtx);
}

/* ---- manager thread ---- */

static int poll_timeout(void)
{
    long long next = 0;
    long long now = now_ms();

    if (reconcile_at)
        next = reconcile_at;
    if (mon_restart_at && (!next || mon_restart_at < next))
        next = mon_restart_at;

#ifdef HAVE_BT_RECEIVER
    {
        int rx = bt_rx_mgr_timeout();
        if (rx >= 0 && (!next || now + rx < next))
            next = now + rx;
    }
#endif
#ifdef HAVE_BT_AVRCP_METADATA
    {
        int avrcp = hiby_bt_avrcp_timeout();
        if (avrcp >= 0 && (!next || now + avrcp < next))
            next = now + avrcp;
    }
#endif

    if (!next)
        return -1;
    return next <= now ? 0 : (int)MIN(next - now, 60000);
}

/* ---- volume ---- */

/* Sent to bluealsa's PCM, as sys_server's BT:ABSVOL did: with
 * --a2dp-volume it passes it on to the sink (BlueZ's transport Volume,
 * AVRCP absolute volume) instead of scaling the audio itself.
 *
 * The other way, the headset changing its volume shows up as a change of
 * that same PCM volume, as does each one we set ourselves, a moment
 * later. What we sent in the last ECHO_MS is taken for our own. */
#define ECHO_MS     2000

static pthread_mutex_t vol_mtx = PTHREAD_MUTEX_INITIALIZER;
static int vol_sent = -1;                       /* vol_mtx */
static char vol_sent_mac[HIBY_BT_MAC_LEN];      /* vol_mtx */
static struct { int vol; long long at; } vol_echo[8];   /* vol_mtx */
static int vol_echo_next;                       /* vol_mtx */
static volatile int vol_remote = -1;            /* atomic */
static volatile int vol_remote_post;            /* atomic */

static void volume_work(void)
{
    char mac[HIBY_BT_MAC_LEN];
    char path[96];
    uint8_t buf[128];
    struct dbus_w w;
    bool same;
    int vol;

    if (!vol_changed || !__sync_lock_test_and_set(&vol_changed, 0))
        return;

    vol = vol_want;
    if (!route_connected(mac))
        return;

    pthread_mutex_lock(&vol_mtx);
    same = vol == vol_sent && mac_eq(mac, vol_sent_mac);
    pthread_mutex_unlock(&vol_mtx);
    if (same)
        return;

    sink_pcm_path(mac, path, sizeof(path));
    dbus_w_init(&w, buf, sizeof(buf));
    dbus_w_str(&w, "org.bluealsa.PCM1");
    dbus_w_str(&w, "Volume");
    dbus_w_sig(&w, "q");
    dbus_w_u16(&w, vol << 8 | vol);     /* left, right; no mute bits */

    if (dbus_send(&hiby_bt_bus, DBUS_METHOD_CALL, DBUS_NO_REPLY_EXPECTED,
                  "org.bluealsa", path, "org.freedesktop.DBus.Properties",
                  "Set", NULL, 0, "ssv", &w))
    {
        pthread_mutex_lock(&vol_mtx);
        vol_sent = vol;
        snprintf(vol_sent_mac, sizeof(vol_sent_mac), "%s", mac);
        vol_echo[vol_echo_next].vol = vol;
        vol_echo[vol_echo_next].at = now_ms();
        vol_echo_next = (vol_echo_next + 1) % ARRAYLEN(vol_echo);
        pthread_mutex_unlock(&vol_mtx);
    }
}

void hiby_bt_sink_volume_changed(const char *pcm_path, int vol)
{
    char mac[HIBY_BT_MAC_LEN], routed[HIBY_BT_MAC_LEN];
    long long now = now_ms();

    if (!sink_path_mac(pcm_path, mac) || !route_connected(routed) ||
        !mac_eq(mac, routed))
        return;

    pthread_mutex_lock(&vol_mtx);
    for (unsigned i = 0; i < ARRAYLEN(vol_echo); i++)
    {
        if (vol_echo[i].vol == vol && now - vol_echo[i].at < ECHO_MS)
        {
            vol_echo[i].at = 0;     /* ours, and only once */
            pthread_mutex_unlock(&vol_mtx);
            return;
        }
    }
    /* That's where the sink is now: nothing to send back for it */
    vol_sent = vol;
    snprintf(vol_sent_mac, sizeof(vol_sent_mac), "%s", mac);
    pthread_mutex_unlock(&vol_mtx);

    vol_remote = vol;
    __sync_lock_test_and_set(&vol_remote_post, 1);
}

void hiby_bt_volume_followed(int vol)
{
    pthread_mutex_lock(&vol_mtx);
    vol_sent = vol;
    pthread_mutex_unlock(&vol_mtx);
}

bool hiby_bt_take_volume(int *vol)
{
    *vol = __sync_lock_test_and_set(&vol_remote, -1);
    return *vol >= 0;
}

static void *bt_thread(void *arg)
{
    sigset_t set;
    (void)arg;

    /* SIGIO is for the local PCM device's handler on the main thread */
    sigemptyset(&set);
    sigaddset(&set, SIGIO);
    pthread_sigmask(SIG_BLOCK, &set, NULL);

    /* Routing needs the PCM layer up (local device open) */
    while (!pcm_is_initialized())
        usleep(100000);

    monitor_start();

    for (;;)
    {
        struct pollfd pfd[3];
        int nfds = 0;
        int mon_idx = -1, rx_idx = -1;

        pfd[nfds].fd = wake_pipe[0];
        pfd[nfds].events = POLLIN;
        pfd[nfds++].revents = 0;
        if (mon_fd >= 0)
        {
            mon_idx = nfds;
            pfd[nfds].fd = mon_fd;
            pfd[nfds].events = POLLIN;
            pfd[nfds++].revents = 0;
        }
#ifdef HAVE_BT_RECEIVER
        if (bt_rx_mgr_fd() >= 0)
        {
            rx_idx = nfds;
            pfd[nfds].fd = bt_rx_mgr_fd();
            pfd[nfds].events = POLLIN;
            pfd[nfds++].revents = 0;
        }
#endif

        if (poll(pfd, nfds, poll_timeout()) < 0 && errno != EINTR)
            usleep(100000);

        if (pfd[0].revents)
        {
            char buf[32];
            while (read(wake_pipe[0], buf, sizeof(buf)) > 0);
        }

        if (__sync_lock_test_and_set(&output_lost, 0))
            on_output_lost();

        if (mon_idx >= 0 && pfd[mon_idx].revents && mon_fd >= 0)
            monitor_read();

#ifdef HAVE_BT_RECEIVER
        if (rx_idx >= 0 && pfd[rx_idx].revents)
            bt_rx_mgr_read();
        bt_rx_mgr_work();
#else
        (void)rx_idx;
#endif

        run_command();

        if (mon_restart_at && now_ms() >= mon_restart_at)
            monitor_start();

        if (reconcile_at && now_ms() >= reconcile_at)
        {
            reconcile_at = 0;
            reconcile();
        }

        volume_work();
#ifdef HAVE_BT_AVRCP_METADATA
        hiby_bt_avrcp_work(route_connected(NULL));
#endif
    }

    return NULL;
}

/* ---- Rockbox side (any thread, never blocks) ---- */

void hiby_bt_init(void)
{
    pthread_attr_t attr;
    pthread_t thread;

    if (started)
        return;

#if defined(HIBY_STOP_SYS_SERVER) && !defined(HAVE_BT_AVRCP_SYS_SERVER)
    /* The stock sys_server daemon serves the stock player's commands.
     * Rockbox sends it none any more: the track info player and the sink
     * volume are ours (bt-mpris-hiby.c, volume_work()). Running, it only
     * costs some 20 wakeups a second, and at the first Bluetooth power-on
     * it registers a player of its own with BlueZ (and connects to the
     * stock player's last device). The SD card stays mounted without it.
     * Nothing restarts it: init starts it once (S50sys_server). Before
     * anything here can power Bluetooth on. */
    pid_t sys_server = hiby_bt_find_pid("sys_server");
    if (sys_server > 0)
        kill(sys_server, SIGTERM);
#endif

    if (pipe(wake_pipe) < 0)
        return;

    for (int i = 0; i < 2; i++)
    {
        fcntl(wake_pipe[i], F_SETFL, fcntl(wake_pipe[i], F_GETFL) | O_NONBLOCK);
        fcntl(wake_pipe[i], F_SETFD, FD_CLOEXEC);
    }

#ifdef HAVE_BT_AVRCP_METADATA
    hiby_bt_avrcp_init();
#endif
    hiby_bt_bus_init();

    pthread_attr_init(&attr);
    pthread_attr_setdetachstate(&attr, PTHREAD_CREATE_DETACHED);
    started = pthread_create(&thread, &attr, bt_thread, NULL) == 0;
    pthread_attr_destroy(&attr);
}

void hiby_bt_get_route(struct hiby_bt_route *r)
{
    pthread_mutex_lock(&st_mtx);
    *r = route;
    pthread_mutex_unlock(&st_mtx);
}

void hiby_bt_set_volume(int volume)
{
    vol_want = volume;
    __sync_lock_test_and_set(&vol_changed, 1);
    hiby_bt_wake();
}

long hiby_bt_take_event(void)
{
    if (pending_event)
        return __sync_lock_test_and_set(&pending_event, 0);
    if (vol_remote_post && __sync_lock_test_and_set(&vol_remote_post, 0))
        return SYS_BT_VOLUME;
#ifdef HAVE_BT_AVRCP_METADATA
    if (hiby_bt_avrcp_take_post())
        return SYS_BT_PLAYER_SETTINGS;
#endif
    return 0;
}

void hiby_bt_notify_output_lost(void)
{
    /* Pause right away; the manager tidies up the route */
    post_event(SYS_BT_UNPLUGGED);
    __sync_lock_test_and_set(&output_lost, 1);
    hiby_bt_wake();
}

bool hiby_bt_cmd_start(const struct hiby_bt_cmd *cmd)
{
    bool ok = false;

    if (!started)
        return false;

    pthread_mutex_lock(&st_mtx);
    if (cmd_state == CMD_IDLE || cmd_state == CMD_DONE)
    {
        cmd_slot = *cmd;
        cmd_state = CMD_PENDING;
        ok = true;
    }
    pthread_mutex_unlock(&st_mtx);

    if (ok)
        hiby_bt_wake();
    return ok;
}

bool hiby_bt_cmd_poll(int *result)
{
    bool done;

    pthread_mutex_lock(&st_mtx);
    done = cmd_state == CMD_DONE;
    if (done)
    {
        if (result)
            *result = cmd_result;
        cmd_state = CMD_IDLE;
    }
    pthread_mutex_unlock(&st_mtx);

    return done;
}
