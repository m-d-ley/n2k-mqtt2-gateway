# PlatformIO post-build script: erzeugt merged-firmware.bin (Gesamtabbild fuer Flash bei 0x0)
# Unterstuetzt sowohl altes (tool-esptoolpy, esptool.py) als auch neues (tool-esptool, esptool) Paketlayout.
Import("env")
import os
import shutil
import subprocess
import sys

def pkg_dir(platform, names):
    for name in names:
        try:
            d = platform.get_package_dir(name)
        except Exception:
            d = None
        if d and os.path.isdir(d):
            return d
    return None

def find_esptool(platform):
    d = pkg_dir(platform, ["tool-esptoolpy", "tool-esptool"])
    if d:
        for cand in ["esptool.py", "esptool", "esptool.exe"]:
            path = os.path.join(d, cand)
            if os.path.isfile(path):
                return path
    return shutil.which("esptool") or shutil.which("esptool.py")

def merge_image(source, target, env):
    platform = env.PioPlatform()
    build_dir = env.subst("$BUILD_DIR")
    esptool = find_esptool(platform)
    fw_dir = pkg_dir(platform, ["framework-arduinoespressif32"])
    boot_app0 = os.path.join(fw_dir, "tools", "partitions", "boot_app0.bin") if fw_dir else None
    out = os.path.join(build_dir, "merged-firmware.bin")
    if not esptool or not boot_app0 or not os.path.isfile(boot_app0):
        print("WARNUNG: esptool oder boot_app0.bin nicht gefunden, kein Gesamtabbild erzeugt")
        return
    cmd = []
    if esptool.endswith(".py"):
        cmd = [sys.executable, esptool]
    else:
        cmd = [esptool]
    cmd += [
        "--chip", "esp32", "merge_bin", "-o", out,
        "--flash_mode", "dio", "--flash_freq", "40m", "--flash_size", "4MB",
        "0x1000", os.path.join(build_dir, "bootloader.bin"),
        "0x8000", os.path.join(build_dir, "partitions.bin"),
        "0xe000", boot_app0,
        "0x10000", os.path.join(build_dir, env.subst("${PROGNAME}.bin")),
    ]
    subprocess.check_call(cmd)
    print("Gesamtabbild erzeugt:", out)

env.AddPostAction("$BUILD_DIR/${PROGNAME}.bin", merge_image)
