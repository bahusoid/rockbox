#ifndef __HIBY_BLUETOOTH_H__
#define __HIBY_BLUETOOTH_H__

#include <stdbool.h>

int hiby_bluetooth_menu(void);

bool bt_is_enabled_fast(void);
bool bt_disable(void);
bool bt_enable(void);

#endif /* __HIBY_BLUETOOTH_H__ */
