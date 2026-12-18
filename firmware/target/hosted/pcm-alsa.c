/***************************************************************************
 *             __________               __   ___.
 *   Open      \______   \ ____   ____ |  | _\_ |__   _______  ___
 *   Source     |       _//  _ \_/ ___\|  |/ /| __ \ /  _ \  \/  /
 *   Jukebox    |    |   (  <_> )  \___|    < | \_\ (  <_> > <  <
 *   Firmware   |____|_  /\____/ \___  >__|_ \|___  /\____/__/\_ \
 *                     \/            \/     \/    \/            \/
 *
 * Copyright (C) 2010 Thomas Martitz
 * Copyright (c) 2020 Solomon Peachy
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

/*
 * Based, but heavily modified, on the example given at
 * http://www.alsa-project.org/alsa-doc/alsa-lib/_2test_2pcm_8c-example.html
 *
 * The local device uses the so-called unsafe async callback method.
 *
 * To make the async callback safer, an alternative stack is installed, since
 * it's run from a signal hanlder (which otherwise uses the user stack).
 * With PCM_ALSA_TICK_PUMP the tick task tops it up instead (no SIGIO).
 *
 * Hot-pluggable outputs (e.g. a Bluetooth A2DP sink, see
 * pcm_alsa_device_is_hotplug()) work differently. Their ALSA calls can block
 * for a long time, or for good when the device disappears, so no Rockbox
 * thread ever touches such a handle. Each one is owned by a pthread of its
 * own ("ext output") that opens, configures, pumps and closes it. Rockbox
 * threads only record what they want (play/stop/rate) under pcm_mtx and
 * kick that thread. A stuck ext thread is simply abandoned.
 *
 * Threading rules for this file:
 *  - Rockbox threads (all running on the process main thread) and the SIGIO
 *    handler (or the tick pump) may only do fast ALSA calls on the local
 *    handle.
 *  - Ext threads are plain pthreads: no Rockbox kernel calls (sleep, yield,
 *    queues...). They only take pcm_mtx for short sections (never across an
 *    ALSA call on their own handle) and never hold ext->mtx while taking it.
 *    Lock order: pcm_mtx -> ext->mtx.
 *  - pcm_alsa_route_*() may block; call them only from a pthread, never
 *    from a Rockbox thread.
 */

#include "autoconf.h"

#include <stdlib.h>
#include <stdbool.h>
#include <string.h>
#include <errno.h>
#include <time.h>
#include <alsa/asoundlib.h>

//#define LOGF_ENABLE

#include "system.h"
#include "debug.h"
#include "kernel.h"
#include "panic.h"

#include "pcm.h"
#include "pcm-internal.h"
#include "pcm_mixer.h"
#include "pcm_sampr.h"
#include "pcm_sink.h"
#include "audiohw.h"
#include "pcm-alsa.h"
#include "fixedpoint.h"

#include "logf.h"

#include <pthread.h>
#include <signal.h>

/* plughw:0,0 works with both, however "default" is recommended.
 * default doesnt seem to work with async callback but doesn't break
 * with multple applications running */
#define DEFAULT_PLAYBACK_DEVICE "plughw:0,0"
#define DEFAULT_CAPTURE_DEVICE "default"

#if MIX_FRAME_SAMPLES < 512
#error "MIX_FRAME_SAMPLES needs to be at least 512!"
#elif MIX_FRAME_SAMPLES < 1024
#warning "MIX_FRAME_SAMPLES <1024 may cause dropouts!"
#endif

/* PCM_DC_OFFSET_VALUE is a workaround for eros q hardware quirk */
#if !defined(PCM_DC_OFFSET_VALUE)
# define PCM_DC_OFFSET_VALUE 0
#endif

static const snd_pcm_access_t access_ = SND_PCM_ACCESS_RW_INTERLEAVED; /* access mode */
#if defined(HAVE_ALSA_32BIT)
static const snd_pcm_format_t format = SND_PCM_FORMAT_S32_LE;    /* sample format */
typedef int32_t sample_t;
#else
static const snd_pcm_format_t format = SND_PCM_FORMAT_S16;    /* sample format */
typedef int16_t sample_t;
#endif
static const int channels = 2;                                /* count of channels */

/* ---- Local device (the one opened by sink_dma_init) ---- */
static unsigned int real_sample_rate;
static unsigned int last_sample_rate;   /* rate the local handle is set up for */

static snd_pcm_t *handle = NULL;
static snd_pcm_sframes_t buffer_size;
static snd_pcm_sframes_t period_size;
static sample_t *frames = NULL;

static snd_async_handler_t *ahandler = NULL;
#ifndef PCM_ALSA_TICK_PUMP
static long signal_stack[SIGSTKSZ/sizeof(long)];
static bool signal_stack_installed = false;
#endif
static bool cleanup_registered = false;

static const char *playback_dev = DEFAULT_PLAYBACK_DEVICE;

#ifdef HAVE_RECORDING
static void *pcm_data_rec = DEFAULT_CAPTURE_DEVICE;
static const char *capture_dev = NULL;
static snd_pcm_stream_t current_alsa_mode;  /* SND_PCM_STREAM_PLAYBACK / _CAPTURE */
#endif

static const char *current_alsa_device;

/* ---- Shared playback state, protected by pcm_mtx ---- */
static pthread_mutex_t pcm_mtx;
static pthread_once_t pcm_mtx_once = PTHREAD_ONCE_INIT;
/* Lock depth of the current pcm_mtx owner. Only changed while holding
 * pcm_mtx, so whoever just acquired it reads a stable value. */
static int pcm_lock_depth = 0;

static const void  *pcm_data = 0;
static size_t       pcm_size = 0;

static bool stream_active = false;  /* the PCM core wants audio flowing */
static unsigned int stream_gen = 0; /* bumped by every sink_dma_start */
static unsigned int want_rate = 0;  /* rate last requested by set_freq */

struct ext_out;
static struct ext_out *ext_active = NULL; /* hot-plug output in use */
static bool out_hold = false;             /* no output at all for now */

static unsigned int xruns = 0;

/* ---- Platform hooks ---- */

__attribute__((weak)) void pcm_alsa_adjust_buffering(snd_pcm_sframes_t *period_size,
                                                      snd_pcm_sframes_t *buffer_size,
                                                      const char *device)
{
    /* Default: no adjustment */
    (void)period_size;
    (void)buffer_size;
    (void)device;
}

__attribute__((weak)) snd_pcm_uframes_t pcm_alsa_start_threshold(snd_pcm_sframes_t buffer_size,
                                                                   snd_pcm_sframes_t period_size,
                                                                   const char *device)
{
    /* Default: start when buffer is half full */
    (void)period_size;
    (void)device;
    return buffer_size / 2;
}

__attribute__((weak)) bool pcm_alsa_device_is_hotplug(const char *device)
{
    (void)device;
    return false;
}

__attribute__((weak)) void pcm_alsa_device_lost(const char *device)
{
    /* Called on the ext output's own thread after playback already moved
     * back to the local device. */
    (void)device;
}

void pcm_alsa_set_playback_device(const char *device)
{
    playback_dev = device;
}

#ifdef HAVE_RECORDING
void pcm_alsa_set_capture_device(const char *device)
{
    capture_dev = device;
}
#endif

/* ---- Locking ---- */

static void pcm_mtx_init(void)
{
    pthread_mutexattr_t attr;
    pthread_mutexattr_init(&attr);
    pthread_mutexattr_settype(&attr, PTHREAD_MUTEX_RECURSIVE);
    pthread_mutex_init(&pcm_mtx, &attr);
    pthread_mutexattr_destroy(&attr);
}

static void pcm_lock(void)
{
    pthread_once(&pcm_mtx_once, pcm_mtx_init);
    pthread_mutex_lock(&pcm_mtx);
    pcm_lock_depth++;
}

static void pcm_unlock(void)
{
    pcm_lock_depth--;
    pthread_mutex_unlock(&pcm_mtx);
}

static inline bool local_output_active(void)
{
    return !ext_active && !out_hold;
}

/* ---- Device configuration ---- */

struct alsa_cfg
{
    snd_pcm_sframes_t buffer_size;
    snd_pcm_sframes_t period_size;
    unsigned int rate;
};

/* Set hw and sw params of h for the given rate. Touches no globals, so it
 * may run on any thread for any handle. 'fatal' keeps the historical panic
 * on broken configurations for the local device. On return cfg holds the
 * sizes in use even on failure. */
static int configure_pcm(snd_pcm_t *h, const char *device, unsigned long sampr,
                         struct alsa_cfg *cfg, bool fatal)
{
    int err;
    unsigned int srate;
    snd_pcm_uframes_t size;
    snd_pcm_hw_params_t *params = NULL;
    snd_pcm_sw_params_t *swparams = NULL;

    /* Size playback buffers based on sample rate.

       Buffer size must be at least 4x period size!

       Note these are in FRAMES, and are sized to be about 8.5ms
       for the buffer and 2.1ms for the period
     */
    if (sampr > SAMPR_96) {
        cfg->buffer_size = MIX_FRAME_SAMPLES * 4 * 4;
        cfg->period_size = MIX_FRAME_SAMPLES * 4;
    } else if (sampr > SAMPR_48) {
        cfg->buffer_size = MIX_FRAME_SAMPLES * 2 * 4;
        cfg->period_size = MIX_FRAME_SAMPLES * 2;
    } else {
        cfg->buffer_size = MIX_FRAME_SAMPLES * 4;
        cfg->period_size = MIX_FRAME_SAMPLES;
    }
    cfg->rate = 0;

    pcm_alsa_adjust_buffering(&cfg->period_size, &cfg->buffer_size, device);

    if (snd_pcm_hw_params_malloc(&params) < 0 ||
        snd_pcm_sw_params_malloc(&swparams) < 0)
    {
        err = -ENOMEM;
        goto error;
    }

    /* choose all parameters */
    err = snd_pcm_hw_params_any(h, params);
    if (err < 0)
    {
        if (fatal)
            panicf("Broken configuration for playback: no configurations available: %s", snd_strerror(err));
        goto error;
    }
    /* set the interleaved read/write format */
    err = snd_pcm_hw_params_set_access(h, params, access_);
    if (err < 0)
    {
        if (fatal)
            panicf("Access type not available for playback: %s", snd_strerror(err));
        goto error;
    }
    /* set the sample format */
    err = snd_pcm_hw_params_set_format(h, params, format);
    if (err < 0)
    {
        logf("Sample format not available for playback: %s", snd_strerror(err));
        goto error;
    }
    /* set the count of channels */
    err = snd_pcm_hw_params_set_channels(h, params, channels);
    if (err < 0)
    {
        logf("Channels count (%i) not available for playbacks: %s", channels, snd_strerror(err));
        goto error;
    }
    /* set the stream rate */
    srate = sampr;
    err = snd_pcm_hw_params_set_rate_near(h, params, &srate, 0);
    if (err < 0)
    {
        logf("Rate %luHz not available for playback: %s", sampr, snd_strerror(err));
        goto error;
    }
    cfg->rate = srate;
    if (srate != sampr)
    {
        logf("Rate doesn't match (requested %luHz, get %dHz)", sampr, srate);
        err = -EINVAL;
        goto error;
    }

    /* set the buffer size */
    size = cfg->buffer_size;
    err = snd_pcm_hw_params_set_buffer_size_near(h, params, &size);
    if (err < 0)
    {
        logf("Unable to set buffer size %ld for playback: %s", cfg->buffer_size, snd_strerror(err));
        goto error;
    }
    cfg->buffer_size = size;

    /* set the period size */
    size = cfg->period_size;
    err = snd_pcm_hw_params_set_period_size_near(h, params, &size, NULL);
    if (err < 0)
    {
        logf("Unable to set period size %ld for playback: %s", cfg->period_size, snd_strerror(err));
        goto error;
    }
    cfg->period_size = size;

    /* write the parameters to device */
    err = snd_pcm_hw_params(h, params);
    if (err < 0)
    {
        logf("Unable to set hw params for playback: %s", snd_strerror(err));
        goto error;
    }

    /* Set sw params: playback start threshold and low buffer watermark */
    err = snd_pcm_sw_params_current(h, swparams);
    if (err < 0)
    {
        logf("Unable to determine current swparams for playback: %s", snd_strerror(err));
        goto error;
    }
    err = snd_pcm_sw_params_set_start_threshold(h, swparams,
              pcm_alsa_start_threshold(cfg->buffer_size, cfg->period_size, device));
    if (err < 0)
    {
        logf("Unable to set start threshold mode for playback: %s", snd_strerror(err));
        goto error;
    }
    /* allow the transfer when at least period_size samples can be processed */
    err = snd_pcm_sw_params_set_avail_min(h, swparams, cfg->period_size);
    if (err < 0)
    {
        logf("Unable to set avail min for playback: %s", snd_strerror(err));
        goto error;
    }
    err = snd_pcm_sw_params(h, swparams);
    if (err < 0)
    {
        logf("Unable to set sw params for playback: %s", snd_strerror(err));
        goto error;
    }

    err = 0; /* success */
error:
    if (params)
        snd_pcm_hw_params_free(params);
    if (swparams)
        snd_pcm_sw_params_free(swparams);
    return err;
}

/* (Re)configure the local handle. Caller holds pcm_mtx. */
static int local_configure_locked(unsigned long sampr)
{
    struct alsa_cfg cfg;
    int err = configure_pcm(handle, current_alsa_device, sampr, &cfg, true);

    buffer_size = cfg.buffer_size;
    period_size = cfg.period_size;
    real_sample_rate = cfg.rate;

    free(frames);
    frames = calloc(1, period_size * channels * sizeof(sample_t));

    return err;
}

#if defined(HAVE_ALSA_32BIT)
/* Multiplicative factors applied to each sample */
static int32_t dig_vol_mult_l = 0;
static int32_t dig_vol_mult_r = 0;

void pcm_set_mixer_volume(int vol_db_l, int vol_db_r)
{
    dig_vol_mult_l = fp_factor(fp_div(vol_db_l, 10, 16), 16);
    dig_vol_mult_r = fp_factor(fp_div(vol_db_r, 10, 16), 16);
}
#endif

/* copy pcm samples to a spare buffer, suitable for snd_pcm_writei().
 * Caller holds pcm_mtx. */
static bool copy_frames(sample_t *dst, snd_pcm_sframes_t nframes_total, bool first)
{
    ssize_t nframes, frames_left = nframes_total;
    bool new_buffer = false;

    while (frames_left > 0)
    {
        if (!pcm_size)
        {
            new_buffer = true;
#ifdef HAVE_RECORDING
            switch (current_alsa_mode)
            {
            case SND_PCM_STREAM_PLAYBACK:
#endif
                if (!pcm_play_dma_complete_callback(PCM_DMAST_OK, &pcm_data, &pcm_size))
                {
                    return false;
                }
#ifdef HAVE_RECORDING
                break;
            case SND_PCM_STREAM_CAPTURE:
                if (!pcm_play_dma_complete_callback(PCM_DMAST_OK, &pcm_data, &pcm_size))
                {
                    return false;
                }
                break;
            default:
                break;
            }
#endif
        }

        /* Note:  This assumes stereo 16-bit */
        if (pcm_size % 4)
            panicf("Wrong pcm_size");
        /* the compiler will optimize this test away */
        nframes = MIN((ssize_t)pcm_size/4, frames_left);

#ifdef HAVE_RECORDING
        switch (current_alsa_mode)
        {
        case SND_PCM_STREAM_PLAYBACK:
#endif
#if defined(HAVE_ALSA_32BIT)
            if (format == SND_PCM_FORMAT_S32_LE)
            {
                /* We have to convert 16-bit to 32-bit, the need to multiply the
                 * sample by some value so the sound is not too low */
                const int16_t *pcm_ptr = pcm_data;
                sample_t *sample_ptr = &dst[2*(nframes_total-frames_left)];
                for (int i = 0; i < nframes; i++)
                {
                    *sample_ptr++ = (*pcm_ptr++ * dig_vol_mult_l) + PCM_DC_OFFSET_VALUE;
                    *sample_ptr++ = (*pcm_ptr++ * dig_vol_mult_r) + PCM_DC_OFFSET_VALUE;
                }
            }
            else
#endif
            {
                /* Rockbox and PCM have same format: memcopy */
                memcpy(&dst[2*(nframes_total-frames_left)], pcm_data, nframes * 4);
            }
#ifdef HAVE_RECORDING
            break;
        case SND_PCM_STREAM_CAPTURE:
            memcpy(pcm_data_rec, &dst[2*(nframes_total-frames_left)], nframes * 4);
            break;
        default:
            break;
        }
#endif
        pcm_data += nframes*4;
        pcm_size -= nframes*4;
        frames_left -= nframes;

        if (new_buffer && !first)
        {
            new_buffer = false;
#ifdef HAVE_RECORDING
            switch (current_alsa_mode)
            {
            case SND_PCM_STREAM_PLAYBACK:
#endif
                pcm_play_dma_status_callback(PCM_DMAST_STARTED);
#ifdef HAVE_RECORDING
                break;
            case SND_PCM_STREAM_CAPTURE:
                pcm_rec_dma_status_callback(PCM_DMAST_STARTED);
                break;
            default:
                break;
            }
#endif
        }
    }

    return true;
}

/* ---- Local device: pumped from the SIGIO handler ---- */

static void local_pump_locked(snd_pcm_t *handle)
{
    int err;
    snd_pcm_state_t state = snd_pcm_state(handle);

    if (state == SND_PCM_STATE_XRUN)
    {
        xruns++;
        logf("initial underrun!");
        err = snd_pcm_recover(handle, -EPIPE, 0);
        if (err < 0) {
            logf("XRUN Recovery error: %s", snd_strerror(err));
            return;
        }
    }
    else if (state == SND_PCM_STATE_DRAINING)
    {
        logf("draining...");
        return;
    }
    else if (state == SND_PCM_STATE_SETUP ||
             state == SND_PCM_STATE_OPEN ||
             state == SND_PCM_STATE_DISCONNECTED)
    {
        return;
    }

    if (!frames)
        return;

#ifdef HAVE_RECORDING
    if (current_alsa_mode == SND_PCM_STREAM_PLAYBACK)
    {
#endif
        while (snd_pcm_avail_update(handle) >= period_size)
        {
            if (copy_frames(frames, period_size, false))
            {
            retry:
                err = snd_pcm_writei(handle, frames, period_size);
                if (err == -EPIPE)
                {
                    logf("mid underrun!");
                    xruns++;
                    err = snd_pcm_recover(handle, -EPIPE, 0);
                    if (err < 0) {
                       logf("XRUN Recovery error: %s", snd_strerror(err));
                       return;
                    }
                    goto retry;
                }
                else if (err != period_size)
                {
                    logf("Write error: written %i expected %li", err, period_size);
                    break;
                }
            }
            else
            {
                logf("%s: No Data (%d).", __func__, state);
                break;
            }
        }
#ifdef HAVE_RECORDING
    }
    else if (current_alsa_mode == SND_PCM_STREAM_CAPTURE)
    {
        while (snd_pcm_avail_update(handle) >= period_size)
        {
            int err = snd_pcm_readi(handle, frames, period_size);
            if (err == -EPIPE)
            {
                logf("rec mid underrun!");
                xruns++;
                err = snd_pcm_recover(handle, -EPIPE, 0);
                if (err < 0) {
                   logf("XRUN Recovery error: %s", snd_strerror(err));
                   return;
                }
                continue;  /* buffer contents trashed, no sense in trying to copy */
            }
            else if (err != period_size)
            {
                logf("Read error: read %i expected %li", err, period_size);
                break;
            }

            /* start the fake DMA transfer */
            if (!copy_frames(frames, period_size, false))
            {
                /* do not spam logf */
                /* logf("%s: No Data.", __func__); */
                break;
            }
        }
    }
#endif

    if (snd_pcm_state(handle) == SND_PCM_STATE_PREPARED)
    {
        err = snd_pcm_start(handle);
        if (err < 0) {
            logf("cb start error: %s", snd_strerror(err));
            /* Depending on the error we might be SOL */
        }
    }
}

#ifndef PCM_ALSA_TICK_PUMP
static void async_callback(snd_async_handler_t *ahandler)
{
    snd_pcm_t *h;

    if (!ahandler)
        return;

    h = snd_async_handler_get_pcm(ahandler);
    if (!h)
        return;

    if (pthread_mutex_trylock(&pcm_mtx) != 0)
        return;

    /* pcm_mtx is recursive: the trylock also succeeds when this signal
     * interrupted a thread that already holds it. Pumping then would
     * re-enter code that thread is in the middle of, so skip this period;
     * the buffer holds several. */
    if (pcm_lock_depth == 0 && h == handle && local_output_active())
        local_pump_locked(h);

    pthread_mutex_unlock(&pcm_mtx);
}
#else /* PCM_ALSA_TICK_PUMP */
/* Some drivers (the Ingenic X1600 one on HiBy players) signal a period
 * every few milliseconds whatever period size was asked for, so SIGIO
 * interrupts the main thread hundreds of times a second for mostly nothing.
 * Instead, top the buffer up from the tick, on the tick thread that wakes
 * up every tick anyway. The buffer holds many ticks' worth of audio. */
static void local_tick_pump(void)
{
    snd_pcm_sframes_t avail;

    if (pthread_mutex_trylock(&pcm_mtx) != 0)
        return; /* a Rockbox thread is busy with it: next tick */

    /* Stopped or paused: nothing to feed (no periods elapse then either) */
    if (stream_active && handle && local_output_active())
    {
        /* One cheap query when there is no room for a period yet, which is
         * most ticks. Errors (xrun...) and the rest take the full path. */
        avail = snd_pcm_avail_update(handle);
        if (avail < 0 || avail >= period_size)
            local_pump_locked(handle);
    }

    pthread_mutex_unlock(&pcm_mtx);
}
#endif /* PCM_ALSA_TICK_PUMP */

/* Fill the local buffer, with silence or with real data. */
static void local_prime_locked(bool silent)
{
    snd_pcm_sframes_t avail;
    int guard = 0;

    while ((avail = snd_pcm_avail_update(handle)) >= period_size && guard++ < 64)
    {
        int err;

        if (silent)
            snd_pcm_format_set_silence(format, frames, period_size * channels);
        else if (!copy_frames(frames, period_size, true))
            break;

        err = snd_pcm_writei(handle, frames, period_size);
        if (err < 0)
        {
            logf("Write error: written %i expected %li", err, period_size);
            break;
        }
    }
}

/* Get the local stream running. Caller holds pcm_mtx.
 * Bounded: a device in a state it can't leave must not spin forever. */
static bool local_start_locked(bool silent)
{
#if !defined(AUDIOHW_MUTE_ON_STOP) && defined(AUDIOHW_MUTE_ON_SRATE_CHANGE)
    audiohw_mute(false);
#endif

    if (!handle || !frames)
        return false;

    for (int tries = 0; tries < 8; tries++)
    {
        snd_pcm_state_t state = snd_pcm_state(handle);
        int err;

        logf("PCM State %d", state);

        switch (state)
        {
            case SND_PCM_STATE_RUNNING:
#if defined(AUDIOHW_MUTE_ON_STOP)
                audiohw_mute(false);
#endif
                return true;
            case SND_PCM_STATE_XRUN:
                logf("Trying to recover from underrun");
                err = snd_pcm_recover(handle, -EPIPE, 0);
                if (err < 0)
                {
                    logf("Recovery failed: %s", snd_strerror(err));
                    return false;
                }
                break;
            case SND_PCM_STATE_SETUP:
                err = snd_pcm_prepare(handle);
                if (err < 0)
                {
                    logf("Prepare error: %s", snd_strerror(err));
                    return false;
                }
                break;
            case SND_PCM_STATE_PREPARED:
                local_prime_locked(silent);
                if (!stream_active)
                    return true; /* ran out of data and got stopped */
                err = snd_pcm_start(handle);
                if (err < 0)
                    logf("start error: %s", snd_strerror(err));
                break;
            case SND_PCM_STATE_DRAINING:
                snd_pcm_drop(handle);
                break;
            default:
                logf("Unhandled state: %s", snd_pcm_state_name(state));
                return false;
        }
    }

    return false;
}

/* Stop the stream. Draining a handle whose device has already disappeared
 * can block or fault inside the ALSA plugin. */
static void pcm_alsa_flush_handle(snd_pcm_t *h)
{
    if (snd_pcm_state(h) == SND_PCM_STATE_DISCONNECTED)
        snd_pcm_drop(h);
    else
        snd_pcm_drain(h);
}

static void local_set_rate_locked(unsigned int sampr)
{
    if (!handle || last_sample_rate == sampr)
        return;

    last_sample_rate = sampr;

#ifdef AUDIOHW_MUTE_ON_SRATE_CHANGE
    audiohw_mute(true);
#endif
    snd_pcm_drop(handle);

    local_configure_locked(sampr); // FIXME: check return code?

#if defined(HAVE_NWZ_LINUX_CODEC)
    /* Sony NWZ linux driver uses a nonstandard mecanism to set the sampling rate */
    audiohw_set_frequency(sampr);
#endif
    /* (Will be unmuted by pcm resuming) */
}

/* Make the local device the output again and pick up the stream.
 * Caller holds pcm_mtx. */
static void local_resume_locked(bool silent)
{
    if (!handle)
        return;

    if (want_rate)
        local_set_rate_locked(want_rate);

    if (stream_active)
        local_start_locked(silent);
}

static void close_hwdev(void)
{
    logf("closedev (%p)", handle);

    if (handle) {
        pcm_alsa_flush_handle(handle);
#ifdef AUDIOHW_MUTE_ON_STOP
        audiohw_mute(true);
#endif
        if (ahandler) {
            snd_async_del_handler(ahandler);
            ahandler = NULL;
        }
        snd_pcm_close(handle);

        handle = NULL;
    }
    current_alsa_device = NULL;

#ifdef HAVE_RECORDING
    pcm_data_rec = NULL;
#endif
}

static void alsadev_cleanup(void)
{
    free(frames);
    frames = NULL;
    close_hwdev();
}

/* Open the local device. Runs on Rockbox threads (init, recording). */
static void open_hwdev(const char *device, snd_pcm_stream_t mode)
{
    int err;

    logf("opendev %s (%p)", device, handle);

    if (!device || !*device)
        panicf("%s(): Invalid empty ALSA device", __func__);

    if (handle && current_alsa_device && !strcmp(device, current_alsa_device)
#ifdef HAVE_RECORDING
        && current_alsa_mode == mode
#endif
        && snd_pcm_state(handle) != SND_PCM_STATE_DISCONNECTED)
    {
        return;
    }

    /* Close old handle */
    close_hwdev();

    if ((err = snd_pcm_open(&handle, device, mode, 0)) < 0)
    {
        panicf("%s(): Cannot open device %s: %s", __func__, device, snd_strerror(err));
    }
    last_sample_rate = 0;

    pthread_once(&pcm_mtx_once, pcm_mtx_init);

#ifdef PCM_ALSA_TICK_PUMP
    {
        static bool tick_pump_added = false;
        if (!tick_pump_added)
        {
            tick_add_task(local_tick_pump);
            tick_pump_added = true;
        }
    }
#else
    /* assign alternative stack for the signal handlers (this thread only) */
    if (!signal_stack_installed)
    {
        stack_t ss = {
            .ss_sp = signal_stack,
            .ss_size = sizeof(signal_stack),
            .ss_flags = 0
        };

        err = sigaltstack(&ss, NULL);
        if (err < 0)
        {
            panicf("Unable to install alternative signal stack: %s", strerror(err));
        }
        signal_stack_installed = true;
    }

    err = snd_async_add_pcm_handler(&ahandler, handle, async_callback, NULL);
    if (err < 0)
    {
        panicf("Unable to register async handler: %s", snd_strerror(err));
    }

    /* only modify the stack the handler runs on */
    struct sigaction sa;
    sigaction(SIGIO, NULL, &sa);
    sa.sa_flags |= SA_ONSTACK;
    err = sigaction(SIGIO, &sa, NULL);
    if (err < 0)
    {
        panicf("Unable to install alternative signal stack: %s", strerror(err));
    }
#endif /* PCM_ALSA_TICK_PUMP */

#ifdef HAVE_RECORDING
    current_alsa_mode = mode;
#else
    (void)mode;
#endif
    current_alsa_device = device;

    if (!cleanup_registered)
    {
        atexit(alsadev_cleanup);
        cleanup_registered = true;
    }
}

/* ---- Hot-pluggable ("ext") outputs, each owned by its own pthread ---- */

enum ext_status
{
    EXT_OPENING = 0,
    EXT_READY,
    EXT_FAILED,
    EXT_CLOSED,
};

struct ext_out
{
    pthread_mutex_t mtx;
    pthread_cond_t cond;
    int refs;                   /* atomic; owner thread + creator */

    /* protected by mtx */
    bool kick;
    bool quit;
    enum ext_status status;

    /* private to the ext thread */
    snd_pcm_t *h;
    snd_pcm_sframes_t period;
    snd_pcm_sframes_t buffer;
    unsigned int rate;
    sample_t *frames;
    bool started;
    unsigned int gen;
    int recoveries;

    unsigned int open_rate;     /* set before the thread starts */
    char name[128];
};

/* Only touched by the pcm_alsa_route_*() callers, under route_mtx */
static pthread_mutex_t route_mtx = PTHREAD_MUTEX_INITIALIZER;
static struct ext_out *ext_owned = NULL;

static void ext_unref(struct ext_out *x)
{
    if (__sync_sub_and_fetch(&x->refs, 1) != 0)
        return;

    pthread_cond_destroy(&x->cond);
    pthread_mutex_destroy(&x->mtx);
    free(x->frames);
    free(x);
}

static void ext_set_status(struct ext_out *x, enum ext_status status)
{
    pthread_mutex_lock(&x->mtx);
    x->status = status;
    pthread_cond_broadcast(&x->cond);
    pthread_mutex_unlock(&x->mtx);
}

/* Wake the ext thread. Safe while holding pcm_mtx. */
static void ext_kick(struct ext_out *x)
{
    pthread_mutex_lock(&x->mtx);
    x->kick = true;
    pthread_cond_signal(&x->cond);
    pthread_mutex_unlock(&x->mtx);
}

static void timespec_after_ms(struct timespec *ts, long ms)
{
    clock_gettime(CLOCK_MONOTONIC, ts);
    ts->tv_sec += ms / 1000;
    ts->tv_nsec += (ms % 1000) * 1000000L;
    if (ts->tv_nsec >= 1000000000L)
    {
        ts->tv_sec++;
        ts->tv_nsec -= 1000000000L;
    }
}

static int ext_configure(struct ext_out *x, unsigned int rate)
{
    struct alsa_cfg cfg;
    int err = configure_pcm(x->h, x->name, rate, &cfg, false);

    if (err < 0)
        return err;

    if (!x->frames || cfg.period_size != x->period)
    {
        free(x->frames);
        x->frames = calloc(1, cfg.period_size * channels * sizeof(sample_t));
        if (!x->frames)
            return -ENOMEM;
    }

    x->period = cfg.period_size;
    x->buffer = cfg.buffer_size;
    x->rate = cfg.rate;
    return 0;
}

/* Write whole periods while there is room. Returns false on a device
 * error the stream can't continue after. */
static bool ext_fill(struct ext_out *x)
{
    for (int guard = 0; guard < 64; guard++)
    {
        snd_pcm_sframes_t n = snd_pcm_avail_update(x->h);
        bool ok;

        if (n < 0)
        {
            if (n != -EPIPE && n != -ESTRPIPE)
                return false;
            xruns++;
            if (++x->recoveries > 8 || snd_pcm_recover(x->h, n, 1) < 0)
                return false;
            continue;
        }

        if (n < x->period)
            return true;

        pcm_lock();
        ok = ext_active == x && stream_active && stream_gen == x->gen &&
             copy_frames(x->frames, x->period, !x->started);
        pcm_unlock();

        if (!ok)
            return true; /* stopped, restarted or no more data */

        n = snd_pcm_writei(x->h, x->frames, x->period);
        if (n == -EPIPE || n == -ESTRPIPE)
        {
            xruns++;
            if (++x->recoveries > 8 || snd_pcm_recover(x->h, n, 1) < 0)
                return false;
            n = snd_pcm_writei(x->h, x->frames, x->period);
        }

        if (n < 0 && n != -EAGAIN)
            return false;

        if (n > 0)
            x->recoveries = 0;
    }

    return true;
}

static bool ext_kickstart(struct ext_out *x)
{
    snd_pcm_state_t state = snd_pcm_state(x->h);

    if (state == SND_PCM_STATE_DISCONNECTED || state == SND_PCM_STATE_OPEN)
        return false;

    if (state == SND_PCM_STATE_PREPARED)
    {
        /* Normally the start threshold starts it. Only kick it by hand when
         * data stopped coming before reaching it, never with nothing queued. */
        snd_pcm_sframes_t avail = snd_pcm_avail_update(x->h);
        if (avail < 0)
            return false;
        if (avail >= x->buffer)
            return true;
        return snd_pcm_start(x->h) >= 0;
    }

    return true;
}

/* (Re)start the stream from the current data position */
static bool ext_start(struct ext_out *x)
{
    snd_pcm_state_t state = snd_pcm_state(x->h);

    if (state == SND_PCM_STATE_SETUP || state == SND_PCM_STATE_XRUN)
    {
        if (snd_pcm_prepare(x->h) < 0)
            return false;
    }
    else if (state != SND_PCM_STATE_PREPARED)
    {
        return false;
    }

    x->recoveries = 0;
    if (!ext_fill(x))
        return false;

    x->started = true;
    return ext_kickstart(x);
}

/* The device is gone: hand playback back to the local device right away,
 * then tell the platform. */
static void ext_lost(struct ext_out *x)
{
    bool was_active = false;

    logf("ext output %s lost", x->name);

    pcm_lock();
    if (ext_active == x)
    {
        ext_active = NULL;
        was_active = true;
        /* Silence first: the platform may want to pause on this */
        local_resume_locked(true);
    }
    pcm_unlock();

    if (was_active)
        pcm_alsa_device_lost(x->name);
}

static long ext_pump_interval_ms(const struct ext_out *x)
{
    long ms = 10;

    if (x->rate)
        ms = (long)((long long)x->period * 1000 / x->rate / 4);

    return MAX(4, MIN(ms, 20));
}

static void ext_run(struct ext_out *x)
{
    for (;;)
    {
        bool mine, play, quit;
        unsigned int gen, rate;

        pcm_lock();
        mine = ext_active == x;
        play = mine && stream_active;
        gen = stream_gen;
        rate = want_rate;
        pcm_unlock();

        pthread_mutex_lock(&x->mtx);
        quit = x->quit;
        pthread_mutex_unlock(&x->mtx);

        if (quit)
            return;

        if (mine && rate && rate != x->rate)
        {
            snd_pcm_drop(x->h);
            x->started = false;
            if (ext_configure(x, rate) < 0)
            {
                ext_lost(x);
                return;
            }
        }

        if (play)
        {
            bool ok;

            if (!x->started || x->gen != gen)
            {
                /* new data position: drop whatever is still queued */
                if (x->started)
                    snd_pcm_drop(x->h);
                x->started = false;
                x->gen = gen;
                ok = ext_start(x);
            }
            else
            {
                ok = ext_fill(x) && ext_kickstart(x);
            }

            if (!ok)
            {
                ext_lost(x);
                return;
            }
        }
        else if (x->started)
        {
            snd_pcm_drop(x->h);
            x->started = false;
        }

        pthread_mutex_lock(&x->mtx);
        if (!x->kick && !x->quit)
        {
            if (play)
            {
                struct timespec ts;
                timespec_after_ms(&ts, ext_pump_interval_ms(x));
                pthread_cond_timedwait(&x->cond, &x->mtx, &ts);
            }
            else
            {
                pthread_cond_wait(&x->cond, &x->mtx);
            }
        }
        x->kick = false;
        pthread_mutex_unlock(&x->mtx);
    }
}

static void *ext_thread(void *arg)
{
    struct ext_out *x = arg;
    sigset_t set;
    int err;

    /* SIGIO belongs to the local device's handler on the main thread */
    sigemptyset(&set);
    sigaddset(&set, SIGIO);
    pthread_sigmask(SIG_BLOCK, &set, NULL);

    err = snd_pcm_open(&x->h, x->name, SND_PCM_STREAM_PLAYBACK, 0);
    if (err < 0)
        x->h = NULL;
    else
        err = ext_configure(x, x->open_rate);

    ext_set_status(x, err < 0 ? EXT_FAILED : EXT_READY);

    if (err >= 0)
        ext_run(x);

    /* May block for good on a vanished device: that only parks this
     * thread, nobody waits for it without a timeout. */
    if (x->h)
        snd_pcm_close(x->h);
    x->h = NULL;

    ext_set_status(x, EXT_CLOSED);
    ext_unref(x);
    return NULL;
}

static struct ext_out *ext_create(const char *device)
{
    struct ext_out *x = calloc(1, sizeof(*x));
    pthread_condattr_t cattr;
    pthread_attr_t attr;
    pthread_t thread;

    if (!x)
        return NULL;

    snprintf(x->name, sizeof(x->name), "%s", device);
    x->refs = 2;
    x->status = EXT_OPENING;

    pthread_mutex_init(&x->mtx, NULL);
    pthread_condattr_init(&cattr);
    pthread_condattr_setclock(&cattr, CLOCK_MONOTONIC);
    pthread_cond_init(&x->cond, &cattr);
    pthread_condattr_destroy(&cattr);

    pcm_lock();
    x->open_rate = want_rate ? want_rate :
                   last_sample_rate ? last_sample_rate :
                   hw_freq_sampr[HW_FREQ_DEFAULT];
    pcm_unlock();

    pthread_attr_init(&attr);
    pthread_attr_setdetachstate(&attr, PTHREAD_CREATE_DETACHED);
    if (pthread_create(&thread, &attr, ext_thread, x) != 0)
    {
        pthread_attr_destroy(&attr);
        x->refs = 1;
        ext_unref(x);
        return NULL;
    }
    pthread_attr_destroy(&attr);

    return x;
}

/* Wait until the ext thread leaves 'from', or the timeout expires */
static enum ext_status ext_wait(struct ext_out *x, enum ext_status from, long timeout_ms)
{
    struct timespec ts;
    enum ext_status status;

    timespec_after_ms(&ts, timeout_ms);

    pthread_mutex_lock(&x->mtx);
    while (x->status == from)
    {
        if (pthread_cond_timedwait(&x->cond, &x->mtx, &ts) == ETIMEDOUT)
            break;
    }
    status = x->status;
    pthread_mutex_unlock(&x->mtx);

    return status;
}

/* Tell the ext thread to close its device and drop our reference. Waits
 * up to wait_ms for the device to be closed. */
static void ext_release(struct ext_out *x, long wait_ms)
{
    pthread_mutex_lock(&x->mtx);
    x->quit = true;
    pthread_cond_signal(&x->cond);
    pthread_mutex_unlock(&x->mtx);

    if (wait_ms > 0)
    {
        enum ext_status status = EXT_OPENING;
        struct timespec ts;

        timespec_after_ms(&ts, wait_ms);

        pthread_mutex_lock(&x->mtx);
        while ((status = x->status) != EXT_CLOSED)
        {
            if (pthread_cond_timedwait(&x->cond, &x->mtx, &ts) == ETIMEDOUT)
                break;
        }
        pthread_mutex_unlock(&x->mtx);

        if (status != EXT_CLOSED)
            logf("ext output %s did not close in time", x->name);
    }

    ext_unref(x);
}

/* Stop the local stream at once (no drain); it's being replaced */
static void local_drop_locked(void)
{
    if (handle && local_output_active())
        snd_pcm_drop(handle);
}

#define EXT_CLOSE_WAIT_MS 2000

int pcm_alsa_route_hotplug(const char *device, int open_timeout_ms)
{
    struct ext_out *x, *old;

    if (!device || !*device || !pcm_alsa_device_is_hotplug(device))
        return -EINVAL;

    pthread_mutex_lock(&route_mtx);

    x = ext_create(device);
    if (!x)
    {
        pthread_mutex_unlock(&route_mtx);
        return -ENOMEM;
    }

    /* The current output keeps playing while the new one opens */
    if (ext_wait(x, EXT_OPENING, open_timeout_ms) != EXT_READY)
    {
        logf("ext output %s failed to open", device);
        ext_release(x, 0);
        pthread_mutex_unlock(&route_mtx);
        return -EIO;
    }

    pcm_lock();
    local_drop_locked();
    ext_active = x;
    out_hold = false;
    pcm_unlock();

    ext_kick(x);

    old = ext_owned;
    ext_owned = x;
    if (old)
        ext_release(old, EXT_CLOSE_WAIT_MS);

    pthread_mutex_unlock(&route_mtx);
    return 0;
}

void pcm_alsa_route_local(bool silent_start)
{
    struct ext_out *old;

    pthread_mutex_lock(&route_mtx);

    pcm_lock();
    if (!local_output_active())
    {
        ext_active = NULL;
        out_hold = false;
        local_resume_locked(silent_start);
    }
    pcm_unlock();

    old = ext_owned;
    ext_owned = NULL;
    if (old)
        ext_release(old, EXT_CLOSE_WAIT_MS);

    pthread_mutex_unlock(&route_mtx);
}

void pcm_alsa_route_hold(void)
{
    struct ext_out *old;

    pthread_mutex_lock(&route_mtx);

    pcm_lock();
    local_drop_locked();
    ext_active = NULL;
    out_hold = true;
    pcm_unlock();

    old = ext_owned;
    ext_owned = NULL;
    if (old)
        ext_release(old, EXT_CLOSE_WAIT_MS);

    pthread_mutex_unlock(&route_mtx);
}

/* ---- pcm_sink operations (Rockbox threads) ---- */

static void sink_dma_init(void)
{
    logf("PCM DMA Init");

    audiohw_preinit();

    open_hwdev(playback_dev, SND_PCM_STREAM_PLAYBACK);

    return;
}

static void sink_lock(void)
{
    pcm_lock();
}

static void sink_unlock(void)
{
    pcm_unlock();
}

static void sink_set_freq_nolock(uint16_t freq)
{
    unsigned int sampr = hw_freq_sampr[freq];

    logf("PCM DMA Settings %d %lu", last_sample_rate, sampr);

    want_rate = sampr;

    if (ext_active)
    {
        /* its thread reconfigures it; never block a Rockbox thread on it */
        ext_kick(ext_active);
        return;
    }

    local_set_rate_locked(sampr);
}

static void sink_set_freq(uint16_t freq)
{
    sink_lock();
    sink_set_freq_nolock(freq);
    sink_unlock();
}

static void sink_dma_stop(void)
{
    sink_lock();

    stream_active = false;

    if (ext_active)
        ext_kick(ext_active);
    else if (!out_hold && handle)
    {
        logf("PCM DMA stop (%d)", snd_pcm_state(handle));

        pcm_alsa_flush_handle(handle);
#ifdef AUDIOHW_MUTE_ON_STOP
        audiohw_mute(true);
#endif
    }

    sink_unlock();
}

static void sink_dma_start(const void *addr, size_t size)
{
    logf("PCM DMA start (%p %d)", addr, size);

    sink_lock();

    pcm_data = addr;
    pcm_size = size;
    stream_active = true;
    stream_gen++;

    if (ext_active)
        ext_kick(ext_active);
    else if (!out_hold)
        local_start_locked(false);
    /* else: held, the next route picks the stream up */

    sink_unlock();
}

static void sink_dma_postinit(void)
{
    audiohw_postinit();

#ifdef AUDIOHW_NEEDS_INITIAL_UNMUTE
    audiohw_mute(false);
#endif
}

unsigned int pcm_alsa_get_rate(void)
{
    return real_sample_rate;
}

unsigned int pcm_alsa_get_xruns(void)
{
    return xruns;
}

struct pcm_sink builtin_pcm_sink = {
    .caps = {
        .samprs       = hw_freq_sampr,
        .num_samprs   = HW_NUM_FREQ,
        .default_freq = HW_FREQ_DEFAULT,
    },
    .ops = {
        .init     = sink_dma_init,
        .postinit = sink_dma_postinit,
        .set_freq = sink_set_freq,
        .lock     = sink_lock,
        .unlock   = sink_unlock,
        .play     = sink_dma_start,
        .stop     = sink_dma_stop,
    },
};

#ifdef HAVE_RECORDING
void pcm_rec_lock(void)
{
    sink_lock();
}

void pcm_rec_unlock(void)
{
    sink_unlock();
}

void pcm_rec_dma_init(void)
{
    logf("PCM REC DMA Init");

    open_hwdev(capture_dev, SND_PCM_STREAM_CAPTURE);
}

void pcm_rec_dma_close(void)
{
    logf("Rec DMA Close");
    // close_hwdev();
    open_hwdev(playback_dev, SND_PCM_STREAM_PLAYBACK);
}

void pcm_rec_dma_start(void *start, size_t size)
{
    logf("PCM REC DMA start (%p %d)", start, size);
    pcm_data_rec = start;
    pcm_size = size;

    if (!handle) return;

    while (1)
    {
        snd_pcm_state_t state = snd_pcm_state(handle);

        switch (state)
        {
            case SND_PCM_STATE_RUNNING:
                return;
            case SND_PCM_STATE_XRUN:
            {
                logf("Trying to recover from error");
                int err = snd_pcm_recover(handle, -EPIPE, 0);
                if (err < 0)
                    panicf("Recovery failed: %s", snd_strerror(err));
                continue;
            }
            case SND_PCM_STATE_SETUP:
            {
                int err = snd_pcm_prepare(handle);
                if (err < 0)
                    panicf("Prepare error: %s", snd_strerror(err));
            }
                /* fall through */
            case SND_PCM_STATE_PREPARED:
            {
                int err = snd_pcm_start(handle);
                if (err < 0)
                    panicf("Start error: %s", snd_strerror(err));
                return;
            }
            case SND_PCM_STATE_DRAINING:
                /* run until drained */
                continue;
            default:
                logf("Unhandled state: %s", snd_pcm_state_name(state));
                return;
        }
    }
}

void pcm_rec_dma_stop(void)
{
    logf("Rec DMA Stop");
    close_hwdev();
}

const void * pcm_rec_dma_get_peak_buffer(void)
{
    uintptr_t addr = (uintptr_t)pcm_data_rec;
    return (void*)((addr + 3) & ~3);
}

#ifdef SIMULATOR
void audiohw_set_recvol(int left, int right, int type)
{
    (void)left;
    (void)right;
    (void)type;
}
#endif

#endif /* HAVE_RECORDING */
