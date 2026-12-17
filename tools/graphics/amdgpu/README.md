# pectin-amdgpu

An experimental display bring-up tool for an AMD Polaris card (tested target: Radeon RX 460, DCE 11.2) on the Pi 5's external PCIe lane. It runs on the Pi as root and drives the card's own AtomBIOS display tables through the same interpreter the kernel uses to post the card ([drivers/pci/atom_bios.cpp](../../../drivers/pci/atom_bios.cpp)).

Requirements: a kernel with `pcie1_devices.cpp` that posts the card at boot and publishes `PectinPCIe1UserClient`. The user client maps the register BAR (uncached) and the VRAM BAR (write-combined) into the tool. It refuses non-root callers.

## Build

```sh
tools/graphics/amdgpu/build.sh
```

The binary lands in `build/pectin-amdgpu`. Copy it to the Pi.

## Run

| Command | What it does |
| --- | --- |
| `pectin-amdgpu --rom rx460.rom info` | Parses a VBIOS dump on any machine: connectors, encoders, I2C lines, HPD pins. Touches no hardware. |
| `sudo pectin-amdgpu info` | Same, from the attached card, plus hot-plug state and each monitor's EDID. |
| `sudo pectin-amdgpu modeset` | Sets the preferred EDID mode on the first connector with a monitor and shows a test pattern. |
| `sudo pectin-amdgpu pattern` | Redraws the test pattern into the scanout buffer. |
| `sudo pectin-amdgpu play FILE` | Plays raw video frames into the screen `modeset` set up, scaled by a whole number and centred. Only rows that change are rewritten. |
| `sudo pectin-amdgpu off` | Blanks the CRTC and turns the transmitter off. |

Options: `--connector N`, `--mode edid|1080p|720p|1024x768`, `--hdmi` (HDMI encoder mode instead of DVI), `-v` (trace every command table).

For `play`, convert a video you have on the Mac with ffmpeg. The default input is 480×360, 1 bit per pixel at 30 fps:

```sh
ffmpeg -i input.mp4 -vf scale=480:360 -pix_fmt monob -f rawvideo video.raw
```

Use `--size WxH`, `--fps N`, and `--gray` (with `-pix_fmt gray`) for other material. `-` reads frames from standard input. There is no audio.

The scanout buffer is linear XRGB8888 at VRAM offset 16 MiB. DisplayPort is not supported yet, because it needs link training.

## Safety

The tool writes display-engine registers and runs VBIOS tables with no kernel driver arbitrating. A bad sequence can hang the card; if that happens, power-cycle the Pi and the GPU dock. It never enables bus mastering.
