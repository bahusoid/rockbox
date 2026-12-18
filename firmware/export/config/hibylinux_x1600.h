
#define HIBY_LINUX_X1600

#if !defined(BOOTLOADER) && !defined(SIMULATOR)
#define HAVE_HOSTED_NETLINK_MONITOR
/* The X1600 audio driver signals a period every 5 ms whatever the period
 * size: feed ALSA from the tick instead of from 200 SIGIOs a second */
#define PCM_ALSA_TICK_PUMP
/* Screen off: let the tick ride along with that 5 ms audio timer */
#define HOSTED_TICK_LCD_OFF_SLACK_NS 5000000
#endif
/* USB */
#define HAVE_USB_ADB
#define HAVE_HOST_USB_AUDIO
#define HAVE_USB_POWER
#if !defined(BOOTLOADER) && !defined(SIMULATOR)
/* USB HID (media keys) through the kernel's f_hid gadget function */
#define USB_ENABLE_HID
#endif
#define MODERN_TOUCH_UI

#if !defined(BOOTLOADER) && !defined(SIMULATOR)
#define HAVE_INLINE_REMOTE
#endif

#include "hibylinux.h"