"""Check the ESP32-C5 receiver's beacon reader and channel order on the host."""
import subprocess
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]

with tempfile.TemporaryDirectory(prefix="c5-host-") as temporary:
    binary = Path(temporary) / "c5"
    subprocess.run(["g++", "-std=c++17", "-O1", "-g", "-Wall", "-Wextra", "-fsanitize=address,undefined",
                    "-fno-sanitize-recover=all", "-I", str(ROOT / "include"), "-I", str(ROOT / "c5-scanner/src"),
                    str(ROOT / "tests/c5_host/main.cpp"), "-o", str(binary)], check=True)
    subprocess.run([str(binary)], check=True)
