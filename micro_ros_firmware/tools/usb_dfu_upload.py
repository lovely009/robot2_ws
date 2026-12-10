# PlatformIO custom target `upload_dfu` for solderless USB DFU flashing.
Import("env")  # noqa: F821 (SCons)

import os

script_path = os.path.join(env["PROJECT_DIR"], "tools", "flash_usb_dfu.py")  # noqa: F821
bin_path = "$BUILD_DIR/${PROGNAME}.bin"

env.AddCustomTarget(  # noqa: F821
    name="upload_dfu",
    dependencies=[bin_path],
    actions=[
        env.VerboseAction(  # noqa: F821
            '"$PYTHONEXE" "%s" --bin "%s"' % (script_path, bin_path),
            "Flashing $SOURCE over USB DFU...",
        )
    ],
    title="Upload via USB DFU",
    description="Trigger DFU mode (ROS / 1200bps) and flash firmware.bin with dfu-util",
)
