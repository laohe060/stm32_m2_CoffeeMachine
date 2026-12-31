Import("env")
import os
import shutil

def merge_bin(source, target, env):
    platform = env.PioPlatform()
    board_cfg = env.BoardConfig()
    chip = board_cfg.get("build.mcu", "esp32c3")
    esptool_dir = platform.get_package_dir("tool-esptoolpy")
    framework_dir = platform.get_package_dir("framework-arduinoespressif32")
    esptool_py = os.path.join(esptool_dir, "esptool.py") if esptool_dir else ""
    boot_app0 = os.path.join(framework_dir, "tools", "partitions", "boot_app0.bin") if framework_dir else ""

    build_dir = env.subst("$BUILD_DIR")
    bootloader_bin = os.path.join(build_dir, "bootloader.bin")
    partitions_bin = os.path.join(build_dir, "partitions.bin")
    firmware_bin = os.path.join(build_dir, "firmware.bin")
    merged_bin = os.path.join(build_dir, "esp32_factory_merged.bin")
    named_fw_bin = os.path.join(build_dir, "esp32_firmware.bin")

    if os.path.exists(firmware_bin):
        shutil.copy2(firmware_bin, named_fw_bin)

    python_exe = env.subst("$PYTHONEXE")
    if esptool_py and os.path.exists(esptool_py):
        cmd = [python_exe, esptool_py]
    else:
        cmd = [python_exe, "-m", "esptool"]

    cmd += [
        "--chip", chip,
        "merge_bin",
        "-o", merged_bin,
        "--flash_mode", "dio",
        "--flash_freq", "80m",
        "--flash_size", "4MB",
        "0x0", bootloader_bin,
        "0x8000", partitions_bin,
    ]
    if boot_app0 and os.path.exists(boot_app0):
        cmd += ["0xe000", boot_app0]
    cmd += ["0x10000", firmware_bin]

    print("Generating merged factory binary ({}): {}".format(chip, merged_bin))
    rc = env.Execute(" ".join('"{}"'.format(c) if " " in c else c for c in cmd))
    if rc != 0:
        env.Exit(rc)

env.AddPostAction("$BUILD_DIR/${PROGNAME}.bin", merge_bin)
