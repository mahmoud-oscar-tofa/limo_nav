#!/usr/bin/env python3
"""Report the current Jetson/software inventory as JSON (Python 3.8+)."""

import argparse
import datetime
import json
import os
import platform
import shutil
import subprocess
from importlib import metadata
from pathlib import Path


def read_text(path):
    try:
        return Path(path).read_text().strip("\x00\n ") or None
    except (OSError, UnicodeError):
        return None


def installed_nvidia_packages():
    names = ("nvidia-jetpack", "nvidia-l4t-core", "cuda-toolkit-*", "cuda-cudart-*",
             "libcudnn[0-9]*", "libnvinfer[0-9]*", "tensorrt")
    try:
        # dpkg-query returns 1 for partial matches. Keep the installed rows it did find.
        result = subprocess.run(
            ["dpkg-query", "-W", "-f=${db:Status-Status}\t${Package}\t${Version}\\n", *names],
            capture_output=True, text=True, timeout=15,
        )
    except (OSError, subprocess.TimeoutExpired):
        return None
    if result.returncode not in (0, 1):
        return None
    packages = {}
    for line in result.stdout.splitlines():
        status, name, version = line.split("\t")
        if status == "installed":
            packages[name] = version
    return packages


def package_version(name):
    try:
        return metadata.version(name)
    except metadata.PackageNotFoundError:
        return None


def power_mode():
    try:
        result = subprocess.run(["nvpmodel", "-q"], capture_output=True, text=True, timeout=10)
    except FileNotFoundError:
        return {"status": "tool_missing"}
    except (OSError, subprocess.TimeoutExpired):
        return {"status": "query_failed"}
    if result.returncode or not result.stdout.strip():
        return {"status": "query_failed", "exit_code": result.returncode}
    return {"status": "observed", "output": result.stdout.strip()}


def cuda_check():
    try:
        import torch
        report = {"torch": str(torch.__version__), "cuda_build": torch.version.cuda}
        if not torch.cuda.is_available():
            return dict(report, status="cuda_unavailable")
        result = torch.tensor([2.0], device="cuda").square().item()
        return dict(report, device=torch.cuda.get_device_name(), result=result,
                    status="passed" if result == 4.0 else "wrong_result")
    except (ImportError, OSError, RuntimeError) as error:
        return {"status": "failed", "error_type": type(error).__name__, "detail": str(error)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check-cuda", action="store_true",
                        help="also run a PyTorch CUDA calculation; return 1 if it fails")
    args = parser.parse_args()
    linux_release = read_text("/etc/os-release") or ""
    os_name = next((line.split("=", 1)[1].strip('"') for line in linux_release.splitlines()
                    if line.startswith("PRETTY_NAME=")), platform.system())
    memory = read_text("/proc/meminfo") or ""
    ram_kib = next((int(line.split()[1]) for line in memory.splitlines()
                    if line.startswith("MemTotal:")), None)
    packages = ("torch", "torchvision", "transformers", "ultralytics", "tensorrt")
    board = read_text("/proc/device-tree/model") or read_text("/sys/firmware/devicetree/base/model")
    l4t = read_text("/etc/nv_tegra_release")
    report = {
        "captured_utc": datetime.datetime.now(datetime.timezone.utc).isoformat(),
        "board_model": board, "l4t_release": l4t.splitlines()[0] if l4t else None,
        "architecture": platform.machine(), "kernel": platform.release(),
        "os": os_name, "python": platform.python_version(),
        "ram_total_kib": ram_kib, "workdir_disk_free_bytes": shutil.disk_usage(".").free,
        "ros_distro": os.environ.get("ROS_DISTRO"),
        "tools_on_path": {name: shutil.which(name) is not None
                          for name in ("ros2", "nvcc", "tegrastats", "jetson_clocks")},
        "debian_packages": installed_nvidia_packages(),
        "python_packages": {name: package_version(name) for name in packages},
        "power_mode": power_mode(),
        "cuda_probe": cuda_check() if args.check_cuda else {"status": "skipped"},
    }
    print(json.dumps(report, indent=2, sort_keys=True))
    return int(args.check_cuda and report["cuda_probe"]["status"] != "passed")


if __name__ == "__main__":
    raise SystemExit(main())
