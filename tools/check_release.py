"""Offline consistency checks; no hardware access or third-party Python packages."""

import json
import re
import hashlib
import xml.etree.ElementTree as E
from build_config import ROOT, SOURCES, validate

validate()
assert len(SOURCES) == len(set(SOURCES))
project = E.parse(ROOT / "FurutaShield/STM32CubeIDE/.project")
linked = {
    n.findtext("locationURI")
    for n in project.findall(".//link")
    if n.findtext("type") == "1"
}
assert linked == {"PARENT-2-PROJECT_LOC/" + p for p in SOURCES}, (
    "CubeIDE source manifest stale: run tools/update_cube_project.py"
)
lock = json.loads((ROOT / "ports/acados/UPSTREAM.lock.json").read_text())
for item in lock["patches"] + lock.get("generated_headers", []):
    path = ROOT / "build/acados" / item["path"]
    # Git stores these text files with LF; Windows may check them out with CRLF.
    content = path.read_bytes().replace(b"\r\n", b"\n")
    if hashlib.sha256(content).hexdigest() != item["sha256"]:
        raise ValueError(f"Pinned source checksum mismatch: {path}")
owned = [ROOT / "FurutaShield", ROOT / "tools"]
pio_editor = ROOT / "FurutaShield" / "PlatformIO" / ".vscode"
for folder in owned:
    for p in folder.rglob("*"):
        # PlatformIO writes machine-specific IntelliSense and launch settings locally.
        if p.parent == pio_editor and p.name in {"c_cpp_properties.json", "launch.json"}:
            continue
        if not p.is_file() or any(
            k in p.parts
            for k in ["build", "Debug", "Release", ".pio", ".settings", "__pycache__"]
        ):
            continue
        if p.suffix not in [
            ".py",
            ".m",
            ".h",
            ".c",
            ".cpp",
            ".ini",
            ".json",
            ".ioc",
            ".project",
            ".cproject",
        ] and p.name not in [".project", ".cproject"]:
            continue
        text = p.read_text(encoding="utf-8", errors="replace")
        assert not re.search(r"[A-Za-z]:[\/](?:School|Users)[\/]", text), (
            "Personal path in " + str(p)
        )
mpc_dir = ROOT / "FurutaShield/Firmware/acados_generated/mpc"
mhe_dir = ROOT / "FurutaShield/Firmware/acados_generated/mhe"
assert re.search(r"^#define FURUTASHIELD_N\s+10$", (mpc_dir / "acados_solver_FurutaShield.h").read_text(), re.M)
assert re.search(r"^#define FURUTA_MHE_N\s+8$", (mhe_dir / "acados_solver_furuta_mhe.h").read_text(), re.M)
assert "double time_step = 0.02;" in (mpc_dir / "acados_solver_FurutaShield.c").read_text()
assert "double time_step = 0.02;" in (mhe_dir / "acados_solver_furuta_mhe.c").read_text()
assert all("MPC_setup" not in p and "qpOASES_wrapper" not in p for p in SOURCES)
assert "casadi-matlab" not in "\n".join(SOURCES)
print(
    "Release checks passed:",
    len(SOURCES),
    "shared C/C++/assembly sources; relative paths; pinned acados patches.",
)
