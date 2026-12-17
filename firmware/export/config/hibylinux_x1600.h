
#define HIBY_LINUX_X1600

#if !defined(BOOTLOADER) && !defined(SIMULATOR)
#define HAVE_HOSTED_NETLINK_MONITOR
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