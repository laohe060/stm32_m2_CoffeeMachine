Import("env")
import os
import shutil


def merge_bin(source, target, env):
    platform = env.PioPlatform()
    esptool_dir = platform.get_package_dir("tool-esptoolpy")
    framework_dir = platform.get_package_dir("framework-arduinoespressif32")
    esptool_py = os.path.join(esptool_dir, "esptool.py")
    boot_app0 = os.path.join(framework_dir, "tools", "partitions", "boot_app0.bin")

    build_dir = env.subst("$BUILD_DIR")
    bootloader_bin = os.path.join(build_dir, "bootloader.bin")
    partitions_bin = os.path.join(build_dir, "partitions.bin")
    firmware_bin = os.path.join(build_dir, "firmware.bin")
    merged_bin = os.path.join(build_dir, "esp32c6_wifi_probe_merged.bin")
    named_fw_bin = os.path.join(build_dir, "esp32c6_wifi_probe.bin")

    if os.path.exists(firmware_bin):
        shutil.copy2(firmware_bin, named_fw_bin)

    cmd = [
        env.subst("$PYTHONEXE"),
        esptool_py,
        "--chip", "esp32c6",
        "merge_bin",
        "-o", merged_bin,
        "--flash_mode", "dio",
        "--flash_freq", "80m",
        "--flash_size", "4MB",
        "0x0", bootloader_bin,
        "0x8000", partitions_bin,
        "0xe000", boot_app0,
        "0x10000", firmware_bin,
    ]
    print("Generating merged factory binary:", merged_bin)
    result = env.Execute(" ".join('"{}"'.format(c) if " " in c else c for c in cmd))
    if result != 0:
        print("WARNING: esptool merge_bin exited with code", result)


env.AddPostAction("$BUILD_DIR/${PROGNAME}.bin", merge_bin)
