# USBPD-Stack integration

The C++ firmware calls `usbpd::Port`. The board supplies a register reader
and the available controller objects. Keep the board, controllers and mode
backends alive while the port runs. Call `poll()` and issue mode requests from
the same task.

```cpp
usbpd::Port port{boardBus, fusbBackend, &ptnBackend};
if (port.start({0x22, 0x50}) == usbpd::StartResult::Started) {
    port.poll();
    const auto state = port.state();
}
```

The example shows the default strap addresses. Set an address to zero to
exclude a candidate. The valid seven-bit ranges are 0x22–0x25 for FUSB302B and
0x50–0x53 for PTN5110. Wire INT_N or ALERT as an active-low board input.
The examples run as 5 V Sink/UFP. Set actual I²C wiring and interrupt pins
before flashing.

## STM32 Nucleo examples

Use the `nucleo_f303re`, `nucleo_f446re` or `nucleo_h743zi` PlatformIO
environment from the repository root. Each firmware uses STM32Cube HAL
and the FreeRTOS kernel supplied by the selected Cube package.

Connect PB8 to SCL, PB9 to SDA and PB5 to the controller's active-low
ALERT or INT_N. Use external I²C pull-ups to the board I/O voltage, share
ground with the controller and check the board's connector routing.
The green user LED lights while an explicit USB PD contract is active.

## CMake and MCU ports

`usbpd_attach(firmware stm32)` or `usbpd_attach(firmware esp32s3)` attaches
the stack to an existing CMake target. ESP32-S3 and STM32 FreeRTOS ports
require a 1 kHz tick. For STM32, set the family macro `STM32F3xx`,
`STM32F4xx` or `STM32H7xx` alongside the part and attach the Cube HAL and
FreeRTOS headers. Pass initialized I²C and the ALERT configuration to
`runUsbPdTask()`. The shipped profiles set `USBPD_PORT_POLLING` and sample
the active-low ALERT pin directly in the PD task. Run that task at a 1 ms
cadence. If you build the raw NXP event-driven profile, forward the HAL EXTI
callback to `PD_PortStm32_DispatchExti(GPIO_Pin)` with a FreeRTOS-safe priority.

On Arduino, the C++ backend advances the cooperative clock from `poll()`
and during bounded SDK message waits. The standalone sample runs on
ESP32-S3 via PlatformIO. The raw C SDK entry points remain available.

## FUSB302B core

The core is under `third_party/fusb302/core` and the example configuration is under
`third_party/fusb302/config`. The bundled v4.1.2 core includes the VDM extensions
used by the C++ adapter. The Arduino example and `usbpd_attach()` build it by
default. Board firmware using PlatformIO can add
`pre:third_party/fusb302/platformio.py` to `extra_scripts`. Set
`custom_usbpd_root` to the library checkout path when the library is a
submodule, and `custom_usbpd_fusb302_config` to the board configuration path.
Select the board's FUSB302 power role with `FSC_HAVE_SNK` or `FSC_HAVE_SRC`.
Define `USBPD_PORTABLE_FUSB_HAL=1` when the firmware supplies the C++ HAL
callbacks.

For CMake, `USBPD_ENABLE_FUSB302B=OFF` selects a PTN5110-only build.
`USBPD_FUSB302_CORE_DIR` and `USBPD_FUSB302_CONFIG_DIR` override the bundled
paths when needed. The Arduino example reads the same overrides from the
environment. [onsemi standard terms, §8](https://www.onsemi.com/site/pdf/ONSEMI_T%26C.pdf)

## Mode backends

Pass a `DisplayPortHardware` adapter for DisplayPort or VirtualLink and
`AlternateModeHardware` profiles for the additional modes. The board owns
SAFE state, mux routing, retimers, HPD and any required transceiver. For the
PTN5110 responder, supply Identity VDOs with the product VID and PID. Native
HDMI and MHL require verified profile values and the applicable extra
commands. The host tests use synthetic profiles when testing generic
admission and VDM handling.

[ST-LINE USBPD-Stack wiki](https://www.stline.it/wiki/usbpd-stack/) · [USB PD PDOs](https://www.stline.it/wiki/usb-pd-pdo/)
