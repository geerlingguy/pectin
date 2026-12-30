#pragma once

namespace pectin::usb::host {
// Lets the USB-C port take keyboards, drives and other USB devices. Does nothing unless config.txt asks for it.
void start() noexcept;
}
