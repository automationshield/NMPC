"""Build FurutaShield_NMPC with the STM32CubeIDE headless launcher."""

import argparse
import os
import shutil
import subprocess
import tempfile
from pathlib import Path

from build_config import ROOT
from update_cube_project import update


def find_ide():
    executable = "stm32cubeidec.exe" if os.name == "nt" else "stm32cubeide"
    installed = shutil.which(executable)
    if installed:
        return Path(installed)

    home = os.getenv("STM32CUBEIDE_HOME")
    candidates = [Path(home)] if home else []
    if os.name == "nt":
        candidates.extend(
            sorted(Path("C:/ST").glob("STM32CubeIDE*/STM32CubeIDE"), reverse=True)
        )
    for directory in candidates:
        if (directory / executable).is_file():
            return directory / executable
    return None


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--ide", type=Path, help="Path to the CubeIDE headless executable"
    )
    parser.add_argument(
        "--configuration", choices=["Debug", "Release"], default="Debug"
    )
    args = parser.parse_args()
    ide = args.ide or find_ide()
    if ide is None or not ide.is_file():
        raise SystemExit("Use --ide PATH or set STM32CUBEIDE_HOME.")

    update()
    (ROOT / "build").mkdir(exist_ok=True)
    build_output = (ROOT / "FurutaShield/STM32CubeIDE" / args.configuration).resolve()
    if not build_output.is_relative_to(ROOT.resolve()):
        raise SystemExit("Unsafe build output path")
    if build_output.is_dir():
        shutil.rmtree(build_output)
    work = Path(tempfile.mkdtemp(prefix="cube-workspace-", dir=ROOT / "build"))
    log = ROOT / "build/cube-build.log"
    command = [
        str(ide),
        "--launcher.suppressErrors",
        "-nosplash",
        "-application",
        "org.eclipse.cdt.managedbuilder.core.headlessbuild",
        "-data",
        str(work),
        "-import",
        str(ROOT / "FurutaShield/STM32CubeIDE"),
        "-cleanBuild",
        "FurutaShield_NMPC/" + args.configuration,
        "-no-indexer",
        "-printErrorMarkers",
    ]
    with log.open("w", encoding="utf-8") as stream:
        result = subprocess.run(
            command, cwd=ROOT, stdout=stream, stderr=subprocess.STDOUT
        )
    text = log.read_text(errors="replace")
    elf = (
        ROOT
        / "FurutaShield/STM32CubeIDE"
        / args.configuration
        / "FurutaShield_NMPC.elf"
    )
    if result.returncode or "Build Failed" in text or not elf.is_file():
        raise SystemExit("CubeIDE build failed; see " + str(log))
    print("CubeIDE build passed:", elf)


if __name__ == "__main__":
    main()
