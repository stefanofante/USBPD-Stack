"""Link an explicitly configured local FUSB302B core in the Arduino example."""
import os
from pathlib import Path

Import("env")

core_path = os.environ.get("USBPD_FUSB302_CORE_DIR")
config_path = os.environ.get("USBPD_FUSB302_CONFIG_DIR")
if core_path or config_path:
    core = Path(core_path or "").resolve()
    config = Path(config_path or "").resolve()
    if not (core / "core.h").is_file() or not all(
        (config / name).is_file() for name in ("vendor_info.h", "FSCTypes.h")
    ):
        raise ValueError("Set USBPD_FUSB302_CORE_DIR and USBPD_FUSB302_CONFIG_DIR to a compatible local core and board config.")
    env.Append(
        CPPPATH=[str(config), str(core), str(core / "modules"), str(core / "vdm")],
        CPPDEFINES=[
            ("USBPD_ENABLE_FUSB302B", 1), ("USBPD_PORTABLE_FUSB_HAL", 1),
            "FSC_HAVE_SNK", "FSC_HAVE_VDM", ("PLATFORM_NONE", 1),
            ("TICK_SCALE_TO_MS", 1), ("NUM_PORTS", 1),
        ],
    )
    env.BuildSources(
        "$BUILD_DIR/usbpd-onsemi", str(core),
        src_filter=["-<*>", "+<*.c>", "+<modules/*.c>", "+<vdm/*.c>"],
    )
