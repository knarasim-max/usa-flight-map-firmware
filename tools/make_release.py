#!/usr/bin/env python3
"""Prepare a firmware release for over-the-air updates (and a USB image).

Run from the project folder after a successful build (`pio run`):

    python tools/make_release.py ~/github/flight-map-firmware

It reads FIRMWARE_VERSION and OTA_VERSION_URL from platformio.ini and:
  1. copies the built firmware.bin into the matching folder of your local
     clone of the GitHub repository (e.g. <repo>/usa/firmware.bin),
  2. writes version.json next to it (version, download URL, size, MD5),
  3. writes release/<name>-<version>-full.bin: one complete image (bootloader,
     flash layout and firmware) for a first-time USB flash from a web browser
     with Espressif's web flasher, at address 0x0.

Then commit and push the repository; every board installs the update within
OTA_CHECK_HOURS. Always raise FIRMWARE_VERSION before building a release -
boards only install a version newer than the one they run.
"""
import hashlib
import json
import os
import re
import shutil
import subprocess
import sys

ENV = "esp32-c3-devkitm-1"
HERE = os.path.dirname(os.path.abspath(__file__))
PROJECT = os.path.dirname(HERE)
BUILD = os.path.join(PROJECT, ".pio", "build", ENV)
PIO_HOME = os.environ.get("PLATFORMIO_CORE_DIR", os.path.expanduser("~/.platformio"))


def ini_flag(text, name):
    m = re.search(r"-D\s+" + name + r'=\\"([^"\\]*)\\"', text)
    if not m:
        sys.exit(f"{name} not found in platformio.ini")
    return m.group(1)


def main():
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    repo = os.path.abspath(os.path.expanduser(sys.argv[1]))
    ini = open(os.path.join(PROJECT, "platformio.ini")).read()
    version = ini_flag(ini, "FIRMWARE_VERSION")
    version_url = ini_flag(ini, "OTA_VERSION_URL")
    if "YOUR_GITHUB_USER" in version_url:
        sys.exit("Set OTA_VERSION_URL in platformio.ini to your repository first.")

    # https://raw.githubusercontent.com/<user>/<repo>/<branch>/<folder>/version.json
    m = re.match(r"https://raw\.githubusercontent\.com/[^/]+/[^/]+/[^/]+/(.+)/version\.json$", version_url)
    if not m:
        sys.exit("OTA_VERSION_URL should look like "
                 "https://raw.githubusercontent.com/<user>/<repo>/main/<folder>/version.json")
    folder = m.group(1)
    bin_url = version_url.rsplit("/", 1)[0] + "/firmware.bin"

    app = os.path.join(BUILD, "firmware.bin")
    if not os.path.exists(app):
        sys.exit("No build found - run `pio run` first.")
    data = open(app, "rb").read()
    if b"knarasim" in data or re.search(rb"client_secret=[A-Za-z0-9]{8,}", data):
        sys.exit("The firmware seems to contain an OpenSky secret - not publishing it.")

    # 1 + 2: firmware.bin and version.json in the repository clone
    dest = os.path.join(repo, folder)
    os.makedirs(dest, exist_ok=True)
    shutil.copyfile(app, os.path.join(dest, "firmware.bin"))
    info = {"version": version, "url": bin_url, "size": len(data),
            "md5": hashlib.md5(data).hexdigest()}
    with open(os.path.join(dest, "version.json"), "w") as f:
        json.dump(info, f, indent=2)
        f.write("\n")
    print(f"OTA release {version}: {len(data):,} bytes -> {dest}")

    # 3: complete image for a first USB flash (address 0x0)
    out_dir = os.path.join(PROJECT, "release")
    os.makedirs(out_dir, exist_ok=True)
    full = os.path.join(out_dir, f"{folder.replace('/', '-')}-{version}-full.bin")
    esptool = os.path.join(PIO_HOME, "packages", "tool-esptoolpy", "esptool.py")
    boot_app0 = os.path.join(PIO_HOME, "packages", "framework-arduinoespressif32",
                             "tools", "partitions", "boot_app0.bin")
    subprocess.check_call([sys.executable, esptool, "--chip", "esp32c3", "merge_bin", "-o", full,
                           "--flash_mode", "dio", "--flash_freq", "80m", "--flash_size", "4MB",
                           "0x0", os.path.join(BUILD, "bootloader.bin"),
                           "0x8000", os.path.join(BUILD, "partitions.bin"),
                           "0xe000", boot_app0,
                           "0x10000", app])
    print(f"USB image (flash at 0x0): {full}")
    print("\nNow commit and push the repository, e.g.:")
    print(f'  cd "{repo}" && git add {folder} && git commit -m "Firmware {version}" && git push')


if __name__ == "__main__":
    main()
