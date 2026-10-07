/***************************************************************************
 * HiBy-specific hooks for the hosted ALSA PCM backend
 *
 * Bluetooth (BlueALSA) sinks are hot-pluggable outputs: pcm-alsa.c runs
 * them on their own pthread and only ever switches to them once they are
 * open. Routing itself is decided by the Bluetooth manager (bt-hiby.c).
 ****************************************************************************/

#include "autoconf.h"

#include "pcm-alsa-hiby.h"

#include <ctype.h>
#include <stdio.h>
#include <string.h>
#include <alsa/asoundlib.h>

#if defined(HAVE_HIBY_BLUETOOTH) && !defined(SIMULATOR) && !defined(BOOTLOADER)
#include "bt-hiby.h"
#endif

/* MAC of the routed Bluetooth sink, "XX_XX_XX_XX_XX_XX". Written by the
 * Bluetooth manager thread, read from Rockbox threads: double buffered so
 * a reader never sees a half-written string. */
static char hiby_pcm_bt_mac[2][18];
static volatile int hiby_pcm_bt_mac_idx = -1;

void hiby_pcm_set_bt_mac(const char *mac)
{
    size_t i;
    int idx;
    char *dst;

    if (!mac || !mac[0])
    {
        hiby_pcm_bt_mac_idx = -1;
        __sync_synchronize();
        return;
    }

    idx = hiby_pcm_bt_mac_idx == 0 ? 1 : 0;
    dst = hiby_pcm_bt_mac[idx];

    for (i = 0; mac[i] != '\0' && i + 1 < sizeof(hiby_pcm_bt_mac[0]); i++)
    {
        char c = mac[i];
        if (c == ':')
            c = '_';
        dst[i] = (char)toupper((unsigned char)c);
    }
    dst[i] = '\0';

    __sync_synchronize();
    hiby_pcm_bt_mac_idx = idx;
}

const char *hiby_pcm_get_bt_mac(void)
{
    int idx = hiby_pcm_bt_mac_idx;
    return idx >= 0 ? hiby_pcm_bt_mac[idx] : NULL;
}

bool hiby_pcm_is_bluealsa_device(const char *device)
{
    return device && strstr(device, "bluealsa:") != NULL;
}

/* ===== pcm-alsa.c hook overrides ===== */

bool pcm_alsa_device_is_hotplug(const char *device)
{
    return hiby_pcm_is_bluealsa_device(device);
}

/* Called on the Bluetooth output's thread once playback already went back
 * to the local device. */
void pcm_alsa_device_lost(const char *device)
{
    (void)device;
#if defined(HAVE_HIBY_BLUETOOTH) && !defined(SIMULATOR) && !defined(BOOTLOADER)
    hiby_bt_notify_output_lost();
#endif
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
