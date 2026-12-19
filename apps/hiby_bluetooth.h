#ifndef __HIBY_BLUETOOTH_H__
#define __HIBY_BLUETOOTH_H__

#include <stdbool.h>

int hiby_bluetooth_menu(void);

bool bt_is_enabled_fast(void);
bool bt_disable(void);
bool bt_enable(void);

/* The volume a Bluetooth headset set on itself (SYS_BT_VOLUME) */
void bt_apply_volume(void);

#ifdef HAVE_BT_AVRCP_METADATA
/* Repeat and shuffle as a Bluetooth remote asked for (SYS_BT_PLAYER_SETTINGS) */
void bt_apply_player_settings(void);
#endif

#ifdef HAVE_BT_RECEIVER
/* Receiver mode (the player as a Bluetooth speaker) for as long as its
 * screen is up. Bluetooth must be on. */
void hiby_bt_receiver(void);
#endif

#endif /* __HIBY_BLUETOOTH_H__ */
