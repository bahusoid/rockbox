/***************************************************************************
* HiBy-specific helpers for the hosted ALSA PCM backend
 ****************************************************************************/

#ifndef PCM_ALSA_HIBY_H
#define PCM_ALSA_HIBY_H

#include <stdbool.h>

/* MAC of the Bluetooth sink audio is routed to ("XX_XX_..."), NULL when
 * playing locally. Set by the Bluetooth manager only. */
void hiby_pcm_set_bt_mac(const char *mac);
const char *hiby_pcm_get_bt_mac(void);

/* Device type detection */
bool hiby_pcm_is_bluealsa_device(const char *device);

#endif /* PCM_ALSA_HIBY_H */
