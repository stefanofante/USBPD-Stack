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
