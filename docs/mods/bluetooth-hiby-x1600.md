# Bluetooth Support for Hosted Hiby Rockbox Build

## Notes

*   **Connection:** The fastest way to connect is to navigate straight to `Bluetooth -> Devices`. There if the device is already ON and paired, it will usually connect automatically.
*   **Custom Bootloader Recommended:** The default Rockbox bootloader runs a `bt_suspend` script on boot, killing all BT services and unloading the drivers. This results in a *"Bluetooth is suspended. Resuming may take some time..."* waiting screen. To avoid this, install my modified bootloader, which persists your chosen BT state (enabled or suspended) across reboots.
*   **Bluetooth Control:** You can manage Bluetooth directly from the Status menu:
    *   **Bluetooth:** Toggle On / Off / Suspend *(Suspend kills all BT services, while Off just powers off the BT adapter)*.
    *   **Device:** Press to reconnect headphones; long-press to disconnect.
    *   **Codec:** Manually switch audio codecs *
*   **Unpairing Devices:** To remove a paired device, long-press its name in the **Devices** list.
*   **Troubleshooting Glitches:** If Bluetooth begins to behave erratically, simply Suspend and re-enable it.

---

## Credits

Initially based on [bidhata's patches](https://github.com/bidhata/hiby-r1-rockbox-bt).
