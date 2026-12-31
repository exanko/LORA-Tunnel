"""Exercise the actual MeshCore neighbour search against a synthetic SX1262."""
from pathlib import Path
import os
import subprocess
import tempfile
from check_cardputer_ui import ROOT, compiler
from check_lora_hopping import extract


def check():
    source = (ROOT / "src/scanners.cpp").read_text(encoding="utf-8")
    actual = extract(source, "struct RadioBusLock {") + ";\n"
    for signature in ["void accountRadioListen()", "void stopRadioListen()", "int armRadioReceive()",
                      "void readLoRaPacketLocked(", "void serviceLoRa()", "bool discoverReceiveLocked()",
                      "void serviceDiscover()", "void abortDiscover()",
                      "DiscoverStatus scannersDiscoverStatus()", "bool scannersDiscover()"]:
        actual += extract(source, signature) + "\n"
    fixture = (ROOT / "tests/scanner_host/discover.cpp").read_text(encoding="utf-8")
    with tempfile.TemporaryDirectory(prefix="discover-host-") as temporary:
        work = Path(temporary)
        unit = work / "discover.cpp"
        unit.write_text(fixture.replace("// SCANNER_IMPLEMENTATION", actual), encoding="utf-8")
        cxx = compiler()
        environment = os.environ.copy()
        environment["PATH"] = str(Path(cxx).parent) + os.pathsep + environment.get("PATH", "")
        binary = work / ("discover.exe" if os.name == "nt" else "discover")
        subprocess.run([cxx, "-std=c++14", "-O1", "-Wall", "-Wextra", "-DLORA_TUNNEL_CARDPUTER_ADV",
                        "-I", str(ROOT / "tests/capture_host"), "-I", str(ROOT / "include"),
                        "-I", str(ROOT / "lib/recon/src"), str(unit), "-o", str(binary)],
                       cwd=ROOT, env=environment, check=True)
        result = subprocess.run([str(binary)], cwd=ROOT, env=environment, capture_output=True, text=True)
        if result.returncode:
            raise RuntimeError(result.stdout + result.stderr)
        return result.stdout.strip()


if __name__ == "__main__":
    print(check())
