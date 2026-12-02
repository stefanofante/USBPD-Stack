# onsemi FUSB302B reference core

`core/` contains the onsemi FUSB302B v4.1.2 reference code with USBPD-Stack
VDM adaptations. `config/` supplies reference port capabilities for the
examples. Product firmware supplies its own identity and power configuration.

The C++ port adapter is in `src/fusb302.cpp` relative to the repository root.
Build selection and configuration overrides are documented in
[the integration guide](../../docs/library_usage.md).

The vendor files retain their original copyright and license notices.
