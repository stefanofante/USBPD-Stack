"""Build the bundled FUSB302B core for the selected firmware profile."""
import os
from pathlib import Path

Import("env")

project = Path(env.subst("$PROJECT_DIR"))
root = project / env.GetProjectOption("custom_usbpd_root", ".")
core = Path(os.environ.get("USBPD_FUSB302_CORE_DIR") or root / "third_party/fusb302/core")
config = Path(os.environ.get("USBPD_FUSB302_CONFIG_DIR") or project / env.GetProjectOption(
    "custom_usbpd_fusb302_config", str(root / "third_party/fusb302/config")
))
if not (core / "core.h").is_file() or not all(
    (config / name).is_file() for name in ("vendor_info.h", "FSCTypes.h")
):
    raise ValueError("The FUSB302B core or board configuration is incomplete. Initialize the USBPD-Stack submodule if applicable.")

env.Append(
    CPPPATH=[str(config), str(core.parent), str(core), str(core / "modules"), str(core / "vdm")],
    CPPDEFINES=[
        ("USBPD_ENABLE_FUSB302B", 1), "FSC_HAVE_VDM", ("PLATFORM_NONE", 1),
        ("TICK_SCALE_TO_MS", 1), ("NUM_PORTS", 1),
    ],
)
env.BuildSources(
    "$BUILD_DIR/usbpd-onsemi", str(core),
    src_filter=["-<*>", "+<*.c>", "+<modules/*.c>", "+<vdm/*.c>"],
)
