/***************************************************************************
 * HiBy-specific helpers for the hosted ALSA PCM backend
 ****************************************************************************/

#include "autoconf.h"

#include "pcm-alsa-hiby.h"

#include <ctype.h>
#include <stdio.h>
#include <string.h>
#include <pthread.h>
#include <unistd.h>
#include <alsa/asoundlib.h>

#include "panic.h"
#include "logf.h"

static char hiby_pcm_bt_mac[18];

/* Poll thread for Bluetooth ALSA (async callbacks unreliable with bluealsa) */
static pthread_t hiby_pcm_poll_thread;
static volatile bool hiby_pcm_poll_thread_stop = false;
static bool hiby_pcm_poll_thread_running = false;
static bool hiby_pcm_mutex_initialized = false;
static unsigned int hiby_pcm_poll_interval_us = 10000;

/* Playback state the poll thread sleeps on. The thread pumps only while
 * hiby_pcm_playing is set AND no async handler is registered (the SIGIO
 * handler drives pumping in that case). Otherwise it blocks on the condvar. */
static pthread_mutex_t hiby_pcm_state_mtx = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t hiby_pcm_state_cond = PTHREAD_COND_INITIALIZER;
static bool hiby_pcm_playing = false;
static bool hiby_pcm_async_active = false;

static snd_pcm_t *hiby_poll_handle = NULL;
static pthread_mutex_t *hiby_poll_mtx = NULL;

/* PCM pump from pcm-alsa.c */
void pcm_alsa_pump_locked(snd_pcm_t *handle);

void hiby_pcm_set_bt_mac(const char *mac)
{
    size_t i;

    if (!mac || !mac[0])
    {
        hiby_pcm_bt_mac[0] = '\0';
        return;
    }

    for (i = 0; mac[i] != '\0' && i + 1 < sizeof(hiby_pcm_bt_mac); i++)
    {
        char c = mac[i];
        if (c == ':')
            c = '_';
        hiby_pcm_bt_mac[i] = (char)toupper((unsigned char)c);
    }
    hiby_pcm_bt_mac[i] = '\0';
}

const char *hiby_pcm_get_bt_mac(void)
{
    return hiby_pcm_bt_mac[0] ? hiby_pcm_bt_mac : NULL;
}

bool hiby_pcm_is_bluealsa_device(const char *device)
{
    return device && strstr(device, "bluealsa:") != NULL;
}

/* Local (built-in DAC) ALSA device, used as the safe fallback when a
 * Bluetooth sink cannot be opened. Keep in sync with
 * BT_LOCAL_PLAYBACK_DEVICE in apps/hiby_bluetooth.c. */
#define HIBY_LOCAL_PLAYBACK_DEVICE "plughw:0,0"

/* ===== Weak Symbol Overrides ===== */

/* Recovery when snd_pcm_open() fails. A Bluetooth sink is hot-pluggable
 * and can disappear between routing and open (e.g. while bluealsa
 * re-negotiates a codec), so a failed open must NOT be fatal: fall back
 * to the local DAC. For the local device itself there is nothing to fall
 * back to, so return NULL and let the caller panic (genuine hardware
 * fault). Returning the same device would loop. */
const char *pcm_alsa_open_fallback(const char *device, int err)
{
    (void)err;

    if (hiby_pcm_is_bluealsa_device(device))
        return HIBY_LOCAL_PLAYBACK_DEVICE;

    return NULL;
}

/* Adjust buffer sizes for Bluetooth devices */
void pcm_alsa_adjust_buffering(snd_pcm_sframes_t *period_size_ptr,
                                snd_pcm_sframes_t *buffer_size_ptr,
                                const char *device)
{
    if (!hiby_pcm_is_bluealsa_device(device))
        return;

    /* BlueALSA needs larger buffers to handle wireless latency */
    *period_size_ptr *= 2;
    if (*period_size_ptr < 2048)
        *period_size_ptr = 2048;
    *buffer_size_ptr = *period_size_ptr * 8;
}

/* Adjust start threshold for Bluetooth devices */
snd_pcm_uframes_t pcm_alsa_start_threshold(snd_pcm_sframes_t buffer_size_val,
                                            snd_pcm_sframes_t period_size_val,
                                            const char *device)
{
    if (hiby_pcm_is_bluealsa_device(device) && buffer_size_val > period_size_val)
        return (snd_pcm_uframes_t)(buffer_size_val - period_size_val);

    return (snd_pcm_uframes_t)(buffer_size_val / 2);
}

/* Check if PCM params are ready for pumping */
bool pcm_alsa_params_ready(snd_pcm_sframes_t period_size_val,
                           snd_pcm_sframes_t buffer_size_val,
                           void *frames_ptr)
{
    (void)period_size_val;
    (void)buffer_size_val;
    return frames_ptr != NULL;
}

/* Decide whether to keep existing device or reopen. Signature must match the
 * weak prototype in pcm-alsa.c exactly (same argument order and arity), since
 * the two translation units are linked by symbol name only. */
bool pcm_alsa_keep_device(snd_pcm_t *handle, const char *device,
                          const char *current_device,
                          snd_pcm_stream_t mode, snd_pcm_stream_t current_mode)
{
    (void)mode;
    (void)current_mode;

    if (!device || !*device)
        panicf("pcm_alsa_keep_device: Invalid empty ALSA device");

    /* Compare by string, not pointer: the BT route device string lives in a
     * rotating buffer, so the same logical device can have a different
     * pointer between calls. A pointer compare would wrongly keep/reopen. */
    if (!(handle && current_device && strcmp(device, current_device) == 0))
        return false;

#ifdef HAVE_RECORDING
    if (current_mode != mode)
        return false;
#endif

    /* Check device is still connected */
    return snd_pcm_state(handle) != SND_PCM_STATE_DISCONNECTED;
}

/* ===== Poll Thread Implementation ===== */

static void hiby_pcm_mutex_init_once(pthread_mutex_t *mtx)
{
    pthread_mutexattr_t attr;

    if (hiby_pcm_mutex_initialized)
        return;

    pthread_mutexattr_init(&attr);
    pthread_mutexattr_settype(&attr, PTHREAD_MUTEX_RECURSIVE);
    pthread_mutex_init(mtx, &attr);
    pthread_mutexattr_destroy(&attr);
    hiby_pcm_mutex_initialized = true;
}

/* Pump the PCM on a fixed interval while playing. The thread sleeps on
 * hiby_pcm_state_cond whenever it is not playing or an async handler is
 * registered, so it never wakes periodically in those states. A
 * poll-descriptor-driven variant was tried (wake on snd_pcm_poll_descriptors()
 * readiness) but broke playback on device, so we keep this simple, proven
 * fixed-interval sleep+pump. All handle access is under hiby_poll_mtx, via
 * trylock so the thread stays responsive to stop/route-switch. */
static void *hiby_pcm_poll_thread_fn(void *arg)
{
    (void)arg;

    for (;;)
    {
        bool run;

        pthread_mutex_lock(&hiby_pcm_state_mtx);
        while (!(hiby_pcm_playing && !hiby_pcm_async_active) &&
               !hiby_pcm_poll_thread_stop)
            pthread_cond_wait(&hiby_pcm_state_cond, &hiby_pcm_state_mtx);
        run = !hiby_pcm_poll_thread_stop;
        pthread_mutex_unlock(&hiby_pcm_state_mtx);

        if (!run)
            break;

        if (hiby_poll_handle && hiby_poll_mtx &&
            pthread_mutex_trylock(hiby_poll_mtx) == 0)
        {
            pcm_alsa_pump_locked(hiby_poll_handle);
            pthread_mutex_unlock(hiby_poll_mtx);
        }
        usleep(hiby_pcm_poll_interval_us);
    }

    return NULL;
}

static void hiby_pcm_start_poll_thread(snd_pcm_t *handle, pthread_mutex_t *mtx)
{
    int err;

    hiby_pcm_mutex_init_once(mtx);

    if (hiby_pcm_poll_thread_running)
        return;

    hiby_poll_handle = handle;
    hiby_poll_mtx = mtx;

    pthread_mutex_lock(&hiby_pcm_state_mtx);
    hiby_pcm_poll_thread_stop = false;
    pthread_mutex_unlock(&hiby_pcm_state_mtx);

    err = pthread_create(&hiby_pcm_poll_thread, NULL, hiby_pcm_poll_thread_fn, NULL);
    if (err == 0)
        hiby_pcm_poll_thread_running = true;
    else
        panicf("Unable to start ALSA poll thread: %d", err);
}

static void hiby_pcm_stop_poll_thread(void)
{
    if (!hiby_pcm_poll_thread_running)
        return;

    pthread_mutex_lock(&hiby_pcm_state_mtx);
    hiby_pcm_poll_thread_stop = true;
    hiby_pcm_playing = false;
    pthread_cond_broadcast(&hiby_pcm_state_cond);
    pthread_mutex_unlock(&hiby_pcm_state_mtx);

    pthread_join(hiby_pcm_poll_thread, NULL);
    hiby_pcm_poll_thread_running = false;
    hiby_poll_handle = NULL;
    hiby_poll_mtx = NULL;
}

/* Device lifecycle hooks */
void pcm_alsa_device_opened(snd_pcm_t *handle, const char *device,
                            snd_pcm_stream_t mode, pthread_mutex_t *mtx,
                            bool async_active)
{
    (void)device;
    (void)mode;

    /* With an async handler registered, SIGIO drives pumping and the poll
     * thread stays asleep. Without one (e.g. BlueALSA), the poll thread
     * pumps during playback. */
    pthread_mutex_lock(&hiby_pcm_state_mtx);
    hiby_pcm_async_active = async_active;
    pthread_cond_broadcast(&hiby_pcm_state_cond);
    pthread_mutex_unlock(&hiby_pcm_state_mtx);

    hiby_pcm_start_poll_thread(handle, mtx);
}

void pcm_alsa_device_closing(snd_pcm_t *handle, const char *device)
{
    (void)handle;
    (void)device;

    hiby_pcm_stop_poll_thread();
}

/* Playback hooks from pcm-alsa.c. Wake the poll thread when playback starts
 * and let it sleep again when playback stops. */
void pcm_alsa_playback_started(void)
{
    pthread_mutex_lock(&hiby_pcm_state_mtx);
    hiby_pcm_playing = true;
    pthread_cond_signal(&hiby_pcm_state_cond);
    pthread_mutex_unlock(&hiby_pcm_state_mtx);
}

void pcm_alsa_playback_stopped(void)
{
    pthread_mutex_lock(&hiby_pcm_state_mtx);
    hiby_pcm_playing = false;
    pthread_mutex_unlock(&hiby_pcm_state_mtx);
}

/* ===== Device Switching API ===== */

/* Forward declare public API from pcm-alsa.c */
void pcm_alsa_set_playback_device(const char *device);

/* Record the desired playback device only. The actual device open/close is
 * driven entirely by the normal sink stop/start path (sink_dma_stop closes
 * the handle, sink_dma_start opens playback_dev), so the caller must bracket
 * a device change with a clean engine stop/start (see the BT route code).
 *
 * This function deliberately does NOT touch the live handle or the pump
 * thread: doing so mid-stream (closing the handle the pump is using, then
 * re-priming concurrently) was the source of the route-switch crashes and
 * stalls. Keep it a pure setter. */
int pcm_alsa_switch_playback_device(const char *device)
{
    if (!device || !*device)
        return -1;

    pcm_alsa_set_playback_device(device);
    return 0;
}
