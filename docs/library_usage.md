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

## CMake and MCU ports

`usbpd_attach(firmware stm32)` or `usbpd_attach(firmware esp32s3)` attaches
the stack to an existing CMake target. ESP32-S3 and STM32 FreeRTOS ports
require a 1 kHz tick. For STM32, set the family macro `STM32F3xx`,
`STM32F4xx` or `STM32H7xx` alongside the part and attach the Cube HAL and
FreeRTOS headers. Pass initialized I²C and the ALERT configuration to
`runUsbPdTask()`. Forward the HAL EXTI callback to
`PD_PortStm32_DispatchExti(GPIO_Pin)`. Use an IRQ priority allowed to call
FreeRTOS ISR APIs.

On Arduino, the C++ backend advances the cooperative clock from `poll()`
and during bounded SDK message waits. The standalone sample runs on
ESP32-S3 via PlatformIO. The raw C SDK entry points remain available.

## Optional local FUSB302B core

The public checkout includes the independent C++ adapter under
`include/usbpd/fusb302*.hpp` and `src/fusb302*.cpp`. Build it with a local
FUSB302B v4.1.2-compatible core that implements the managed VDM callbacks,
payload-bearing Enter Mode and the SVID-aware DisplayPort transmit API
declared by the adapter. Use the board's corresponding `FSCTypes.h` and
`vendor_info.h`. The unmodified v4.1.2 download needs these VDM extensions
to support the shared mode engine.

For CMake, define `USBPD_FUSB302_CORE_DIR` and
`USBPD_FUSB302_CONFIG_DIR` before `usbpd_attach()`. The Arduino example
takes the same paths from environment variables. The optional target builds
both controllers and probes them at runtime. Select only the addresses
actually routed to that connector.

The onsemi software terms govern the separately acquired vendor core.
[onsemi standard terms, §8](https://www.onsemi.com/site/pdf/ONSEMI_T%26C.pdf)

## Mode backends

Pass a `DisplayPortHardware` adapter for DisplayPort or VirtualLink and
`AlternateModeHardware` profiles for the additional modes. The board owns
SAFE state, mux routing, retimers, HPD and any required transceiver. For the
PTN5110 responder, supply Identity VDOs with the product VID and PID. Native
HDMI and MHL require verified profile values and the applicable extra
commands. The host tests use synthetic profiles when testing generic
admission and VDM handling.

[ST-LINE USBPD-Stack wiki](https://www.stline.it/wiki/usbpd-stack/) · [USB PD PDOs](https://www.stline.it/wiki/usb-pd-pdo/)
