# Touch Controls

## 1. In Lists and Menus

**Header Taps**
- Tap the title bar to go **Back** or **Cancel**.
- Long-press the left half to return to the **Root Menu**.
- Long-press the right half to go to the **While Playing Screen (WPS)**.

> **Note:** Header taps do not work with the *Snappy* theme.

**Edge Swipes**
*(Note: Swipes must start from the very edge of the screen. Longer swipes are more reliably recognized.)*
- Top to bottom: **Quickscreen**
- Right to left: **While Playing Screen (WPS)**
- Left to right: **Back**

## 2. While Playing Screen (WPS)

**Edge Swipes**
- Top to bottom: **Quickscreen**
- Right to left: **Current Playlist / Cuesheet**
- Left to right: **File Browser**
- Bottom to top: **Context Menu**

## 3. Additional Settings

- **Line Height**: If you have trouble tapping the right element in lists, you can increase the line height using the `Line Padding in Lists` setting (found in *Settings -> General Settings -> Display -> Touchscreen Settings*).
- **Touch Scroll Bar**: By default, 5 mm of the screen is reserved for the scrollbar, so there is no need to make the visible part of the scrollbar huge. Fine-tune it via *Settings -> General Settings -> Display -> Touchscreen Settings -> Touch Scroll Bar Width*. To change the visible scrollbar width, use *Settings -> Theme Settings -> Status-/Scrollbar -> Scroll Bar Width*.
- **Touchscreen Exemptions**: You can disable touch controls in the WPS and/or Lists/Menus (*Settings -> General Settings -> Display -> Touchscreen Settings -> Touchscreen Exemptions*). This is useful if you prefer button navigation.

## 4. Credits

The implementation of gestures, swipes, and kinetic scrolling is based on [**amachronic**'s](https://gerrit.rockbox.org/r/c/rockbox/+/5393) work.