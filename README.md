# USBPD-Stack

<!-- markdownlint-disable MD033 -->
<table>
  <tr>
    <td style="width: 200px; vertical-align: top;">
      <img src="images/usbpd-stack-logo.png" alt="USB PD Stack Logo" width="160" />
    </td>
    <td style="vertical-align: top;">
      <p>
        Open-source distribution of the NXP MCUXpresso USB Power Delivery stack with a modern
        build system, portable HAL adapters, and multi-platform examples maintained by
        <strong>Stefano Fante</strong> (STLINE SRL).
      </p>
      <p>
        Originally derived from MCUXpresso middleware 25.06.00, this repository keeps the
        PTN5110 Type-C Port Controller (TCPC) driver while providing a streamlined
        structure for contemporary embedded toolchains.
      </p>
    </td>
  </tr>
</table>
<!-- markdownlint-enable MD033 -->

![USB PD with one C++ API and two controller paths](images/USBPD-stack.svg)

## Firmware API

`usbpd::Port` verifies the installed chip with read-only I²C transactions
before starting a controller. PTN5110 identification uses VID, PID and
revision. FUSB302B identification uses DEVICE_ID and the configured address
strap. If both candidates respond with valid identities, start returns
`Ambiguous` before either controller is configured.

The firmware uses the same `start()`, `poll()`, `state()` and `modes()`
operations on both paths. The shared policy handles DisplayPort, Thunderbolt
3, VirtualLink and board-supplied HDMI/MHL profiles. Discovery, entry and
exit reserve a single connector route. A different mode requesting an
occupied route receives `Conflict` locally or NAK on USB PD.

| Controller | Source delivery |
| --- | --- |
| PTN5110 | [NXP MCUXpresso core and PTN5110 driver](third_party/nxp_pd/) |
| FUSB302B | [onsemi v4.1.2 core and board defaults](third_party/fusb302/) |

The NXP baseline is 25.06.00 with targeted PTN5110 fixes from 26.09.00.
[NXP middleware](https://github.com/nxp-mcuxpresso/mcuxsdk-middleware-usb/tree/release/26.09.00/pd) · [PTN5110 data sheet](https://www.nxp.com/docs/en/data-sheet/PTN5110.pdf) · [PTN5110NTHQ errata](https://www.nxp.com/docs/en/errata/ES_PTN5110NTHQ.pdf)

## Examples

Run the PlatformIO commands from the repository root. Every firmware example
builds both controller backends and probes the installed chip at startup.

| Framework | Example board | Build |
| --- | --- | --- |
| [Arduino](examples/arduino/main.cpp) | Adafruit QT Py ESP32-S3 N4R2 | `pio run -e usbpd_example_arduino` |
| [Native ESP-IDF](examples/esp32s3/) | ESP32-S3-DevKitC-1 (8 MB flash) | `pio run -d examples/esp32s3` |
| [STM32Cube + FreeRTOS](examples/stm32/) | Nucleo F303RE | `pio run -e nucleo_f303re` |
| [STM32Cube + FreeRTOS](examples/stm32/) | Nucleo F446RE | `pio run -e nucleo_f446re` |
| [STM32Cube + FreeRTOS](examples/stm32/) | Nucleo H743ZI | `pio run -e nucleo_h743zi` |

With an ESP-IDF 5.x shell, the native example also supports
`idf.py -C examples/esp32s3 set-target esp32s3` followed by
`idf.py -C examples/esp32s3 build`.

On Linux, `sh tests/host/run.sh` exercises both chip identities, ambiguous
detection, dispatch and shared DisplayPort policy through simulated NXP callbacks.

## Documentation

- [Board setup, bundled FUSB302B core and MCU ports](docs/library_usage.md)
- [Open tasks and hardware verification](TODO.md)
- [Historical Ellisys reports](docs/compliance_test_report/)
- [Release notes](CHANGELOG.md)

[ST-LINE](https://www.stline.it/) · [ST-LINE USBPD-Stack wiki](https://www.stline.it/wiki/usbpd-stack/) · [USB PD PDOs](https://www.stline.it/wiki/usb-pd-pdo/) · [GitHub wiki](https://github.com/stefanofante/USBPD-Stack/wiki)

## Contributing

1. Fork the repository, create a feature branch, and follow the existing code style.
2. Add or update tests/examples where possible.
3. Run static analysis or builds for the affected targets.
4. Submit a pull request against the `develop` branch with a clear description of the change.

Feel free to open issues for bugs, feature proposals, or integration questions.

## License

The components retain their respective licenses.

- **BSD-3-Clause** for the original NXP USB PD stack sources located in
  `third_party/nxp_pd/`.
- **MIT** for the adaptations and new material authored by Stefano Fante / STLINE SRL.

- **onsemi software terms** for the FUSB302B reference code and its vendor configuration.

See [LICENSE](LICENSE) and the notices in [third_party/fusb302](third_party/fusb302).

## Acknowledgements

- NXP Semiconductors for the original PTN5110 USB PD implementation
- Contributors and testers across the ESP32, STM32, and Arduino communities

Useful references:

- PTN5110 product page – <https://www.nxp.com/products/interfaces/usb-interfaces/usb-type-c/usb-pd-phy-and-cc-logic/usb-pd-tcpc-phy-ic:PTN5110>
- USB Type-C Port Controller Interface Specification – <https://cache.nxp.com/docs/en/user-guide/UM11056.pdf>
