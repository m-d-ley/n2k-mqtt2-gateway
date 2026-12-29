# PlatformIO post-build script: erzeugt merged-firmware.bin (Gesamtabbild fuer Flash bei 0x0)
Import("env")
import os
import subprocess
import sys

def merge_image(source, target, env):
    platform = env.PioPlatform()
    build_dir = env.subst("$BUILD_DIR")
    esptool = os.path.join(platform.get_package_dir("tool-esptoolpy") or "", "esptool.py")
    boot_app0 = os.path.join(platform.get_package_dir("framework-arduinoespressif32") or "",
                             "tools", "partitions", "boot_app0.bin")
    out = os.path.join(build_dir, "merged-firmware.bin")
    if not os.path.exists(esptool) or not os.path.exists(boot_app0):
        print("WARNUNG: esptool.py oder boot_app0.bin nicht gefunden, kein Gesamtabbild erzeugt")
        return
    cmd = [
        sys.executable, esptool, "--chip", "esp32", "merge_bin", "-o", out,
        "--flash_mode", "dio", "--flash_freq", "40m", "--flash_size", "4MB",
        "0x1000", os.path.join(build_dir, "bootloader.bin"),
        "0x8000", os.path.join(build_dir, "partitions.bin"),
        "0xe000", boot_app0,
        "0x10000", os.path.join(build_dir, env.subst("${PROGNAME}.bin")),
    ]
    subprocess.check_call(cmd)
    print("Gesamtabbild erzeugt:", out)

env.AddPostAction("$BUILD_DIR/${PROGNAME}.bin", merge_image)
