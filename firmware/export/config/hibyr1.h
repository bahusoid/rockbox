/*
 * This config file is for the HiBy R1
 */

//#define ROCKBOX_HAS_LOGF

/* For Rolo and boot loader */
#define MODEL_NUMBER 124
#define MODEL_NAME   "HIBY R1"

#define PIVOT_ROOT "/data/mnt/sd_0"
#define MULTIDRIVE_DIR "/data/mnt/usb"

/* LCD dimensions */
/* sqrt(width^2 + height^2) / 4 = 233 */
#define LCD_WIDTH 480
#define LCD_HEIGHT 800
#define LCD_DPI 233

#define HAVE_LCD_SLEEP
#define LCD_SLEEP_TIMEOUT (2*HZ)

#define LCD_DEPTH  16   /* 65536 colours */
#define LCD_PIXELFORMAT RGB565 /* rgb565 */

#define CPU_FREQ           1008000000

#ifndef SIMULATOR
#define HAVE_GENERAL_PURPOSE_LED
#endif

/* define this if you have access to the quickscreen */
#define HAVE_QUICKSCREEN
#define HAVE_HOTKEY

#define HAVE_HEADPHONE_DETECTION
//#define NO_BUTTON_LR

#ifndef BOOTLOADER
#define HAVE_BUTTON_DATA
#define HAVE_TOUCHSCREEN
/* Finger-sized keys, tapped directly, instead of a navigated cursor */
#define HAVE_KBD_POINT_MODE
#endif

#ifndef CONFIG_BACKLIGHT_FADING
#undef CONFIG_BACKLIGHT_FADING
#endif

/* KeyPad configuration for plugins */
#define CONFIG_KEYPAD HIBY_R3PROII_PAD

//unlock_combo ignores pre-button. so it's triggered for both short press or long press release actions
#define DISABLE_ACTION_REMAP_UNLOCK_COMBO
#define BUTTON_NEED_DEV_INPUT_ID

/* Default mapping doesn't support it, but we allow it via remapping */
#define HAVE_VOLUME_IN_LIST

/* Audio codec */
#define HAVE_HIBY_LINUX_CODEC
#define HAVE_HIBY_BLUETOOTH
/* Bluetooth receiver (A2DP sink) mode */
#define HAVE_BT_RECEIVER
/* Track info to Bluetooth headsets and cars (AVRCP) */
#define HAVE_BT_AVRCP_METADATA
/* Through the stock sys_server's player instead of our own */
/* #define HAVE_BT_AVRCP_SYS_SERVER */
/* Stop the stock sys_server daemon at startup: Rockbox needs nothing
 * from it (unless HAVE_BT_AVRCP_SYS_SERVER) */
#define HIBY_STOP_SYS_SERVER

/* We don't have hardware controls */
#define HAVE_SW_TONE_CONTROLS

/* HW codec is flexible */
#define HW_SAMPR_CAPS SAMPR_CAP_ALL_384

/* Battery */
#define BATTERY_TYPES_COUNT  1
#define BATTERY_STATUS_DEV_NAME "axp_battery"
#define HAVE_HIBY_LINUX_POWER_AXP2101
#define CONFIG_BATTERY_MEASURE (VOLTAGE_MEASURE|PERCENTAGE_MEASURE|TIME_MEASURE)

#define BATTERY_CAPACITY_DEFAULT 100 /* default battery capacity */
#define BATTERY_CAPACITY_MIN 100  /* min. capacity selectable */
#define BATTERY_CAPACITY_MAX 100 /* max. capacity selectable */
#define BATTERY_CAPACITY_INC 0   /* capacity increment */

/* Special backlight paths */
#define BACKLIGHT_HIBY

#define MIN_BRIGHTNESS_SETTING      1
#define MAX_BRIGHTNESS_SETTING      100
#define BRIGHTNESS_STEP             5
#define DEFAULT_BRIGHTNESS_SETTING  100

/* ROLO */
#define BOOTFILE_EXT "r1"
#define BOOTFILE     "rockbox." BOOTFILE_EXT
#define BOOTDIR      "/.rockbox"

/* USB */
#define USB_VID_STR "32BB"
#define USB_PID_STR "0101"

/* Generic HiBy stuff */
#include "hibylinux_x1600.h"
