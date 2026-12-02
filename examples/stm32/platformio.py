"""Compile the FreeRTOS kernel shipped with the selected STM32Cube package."""

from pathlib import Path

Import("env")

# Match the family selection used by the PlatformIO STM32Cube builder.
mcu = env.BoardConfig().get("build.mcu")
package = "framework-stm32cube" + mcu[5:7]
cube = Path(env.PioPlatform().get_package_dir(package))
kernel = cube / "Middlewares/Third_Party/FreeRTOS/Source"
port = "portable/GCC/" + env.GetProjectOption("custom_freertos_port")

env.Append(CPPPATH=[
    str(Path(env.subst("$PROJECT_DIR")) / "examples/stm32"),
    str(kernel / "include"),
    str(kernel / port),
])
env.BuildSources("$BUILD_DIR/freertos", str(kernel), src_filter=[
    "-<*>", "+<*.c>", "+<portable/MemMang/heap_4.c>", f"+<{port}/port.c>",
])
