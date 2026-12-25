# Displays

## Underscan

Some TVs cut off the edges of an HDMI picture. If macOS expects this from your TV, **System Settings → Displays** shows an **Underscan** slider that shrinks the desktop until the menu bar and the Dock are visible. macOS remembers the setting for each display. The HDMI signal stays the same and the display hardware does the scaling.

pectin uses the rule of macOS 27.2.1 to decide when the slider appears, based on what the display reports in its EDID.

| Display | Slider |
| --- | --- |
| Reports an HDMI (CTA-861) extension without further details | Shown |
| The same, but says that it does not crop computer formats | Shown for TV formats such as 1080p and 4K only |
| States for each kind of format whether it crops the picture | Shown where it always crops |
| Reports no such extension, or no EDID | Hidden |

The slider can also appear for computer monitors that crop nothing. Macs do the same. It starts at full size, so nothing changes until you move it.

The desktop can be scaled down to half its size. Modes that already need more than that at the chosen setting stay at full size.

### Design

`IOAVFamily` on a Mac reads this information from the EDID. pectin creates the timings itself, so [overscan.hpp](../drivers/display/overscan.hpp) applies the same rule. Project Malum marks every timing as overscanned instead. That also covers TVs that crop without saying so, but it makes a claim for displays that state the opposite. pectin has no setting to force the slider.

Cam396's [underscan support in Project Malum](https://github.com/Cam396/ProjectMalum/blob/1c006ec/docs/OVERSCAN.md) showed which timing field controls the slider and that the swap request carries the smaller rectangle. The implementation here is independent.
