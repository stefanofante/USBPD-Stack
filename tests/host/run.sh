#!/bin/sh
# Compile and run the portable controller selector and simulated NXP VDM adapter.
set -eu
cd "$(dirname "$0")/../.."
build="$(mktemp -d)"
trap 'rm -rf "$build"' EXIT
"${CXX:-c++}" -std=c++17 -Iinclude tests/host/usbpd_port.cpp src/port.cpp -o "$build/port"
"$build/port"
"${CXX:-c++}" -std=c++17 -DPD_CONFIG_TARGET_ARDUINO=1 -Iinclude -Iinclude/phy_interface \
    -Isupport/include -Iport/include tests/host/usbpd_ptn.cpp src/ptn5110.cpp src/port.cpp \
    src/alternate_mode.cpp src/displayport.cpp -o "$build/ptn"
"$build/ptn"

# Use the actual C timer with a single-threaded OSA stub.
"${CC:-cc}" -std=c11 -DPD_CONFIG_TARGET_ARDUINO=1 -Iinclude -Iinclude/phy_interface -Isupport/include \
    -c third_party/nxp_pd/src/usb_pd_timer.c -o "$build/timer.o"
"${CXX:-c++}" -std=c++17 -DPD_CONFIG_TARGET_ARDUINO=1 -Iinclude -Iinclude/phy_interface -Isupport/include \
    tests/host/usbpd_timer.cpp "$build/timer.o" -o "$build/timer"
"$build/timer"

# Compile the bundled vendor sources and portable HAL with both power role paths.
fusb=third_party/fusb302
set -- -DUSBPD_ENABLE_FUSB302B=1 -DUSBPD_PORTABLE_FUSB_HAL=1 -DFSC_HAVE_SNK -DFSC_HAVE_SRC -DFSC_HAVE_VDM \
    -DPLATFORM_NONE=1 -DTICK_SCALE_TO_MS=1 -DNUM_PORTS=1 \
    -Iinclude -I"$fusb/config" -I"$fusb/core" -I"$fusb/core/modules" -I"$fusb/core/vdm"
mkdir "$build/fusb"
for source in "$fusb/core/"*.c "$fusb/core/modules/"*.c "$fusb/core/vdm/"*.c; do
    "${CC:-cc}" -std=gnu11 "$@" -c "$source" -o "$build/fusb/$(basename "$source" .c).o"
done
"${CXX:-c++}" -std=c++17 "$@" tests/host/usbpd_fusb_start.cpp src/fusb302.cpp \
    src/fusb302_hal.cpp src/fusb302_modes.cpp src/alternate_mode.cpp src/displayport.cpp \
    "$build/fusb/"*.o -o "$build/fusb-start"
"$build/fusb-start"
