"""Initialize the pinned gitlinks and prepare a project-local acados build tree."""

import hashlib
import io
import json
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import zipfile

ROOT = Path(__file__).resolve().parents[1]
UPSTREAM = ROOT / "acados"
PORT = ROOT / "ports/acados"
TARGET = ROOT / "build/acados"


def export_repository(repo, revision, destination, paths=()):
    if (
        subprocess.check_output(
            ["git", "rev-parse", "HEAD"], cwd=repo, text=True
        ).strip()
        != revision
    ):
        raise RuntimeError(f"Unexpected dependency revision in {repo}")
    archive = subprocess.check_output(
        ["git", "archive", "--format=zip", revision, *paths], cwd=repo
    )
    with zipfile.ZipFile(io.BytesIO(archive)) as source:
        source.extractall(destination)


def main():
    lock = json.loads((PORT / "UPSTREAM.lock.json").read_text())
    dependencies = {
        Path(path).relative_to("acados"): rev
        for path, rev in lock["submodules"].items()
    }
    subprocess.run(
        ["git", "submodule", "update", "--init", "--depth", "1", "--", "acados"],
        cwd=ROOT,
        check=True,
    )
    subprocess.run(
        ["git", "submodule", "update", "--init", "--depth", "1", "--", *dependencies],
        cwd=UPSTREAM,
        check=True,
    )
    TARGET.parent.mkdir(exist_ok=True)
    with tempfile.TemporaryDirectory(dir=TARGET.parent) as temporary:
        stage = Path(temporary)
        export_repository(
            UPSTREAM, lock["commit"], stage, ["acados", "interfaces", "LICENSE"]
        )
        for path, revision in dependencies.items():
            export_repository(UPSTREAM / path, revision, stage / path)
        # Apply the port to the export, outside the Git context of the enclosing project.
        env = dict(os.environ, GIT_CEILING_DIRECTORIES=str(stage.parent))
        subprocess.run(
            ["git", "apply", "--no-index", str(PORT / "stm32-and-codegen.patch")],
            cwd=stage,
            env=env,
            check=True,
        )
        for name in (
            "external/blasfeo/include/blasfeo_target.h",
            "lib/link_libs.json",
            "bin/t_renderer.exe",
        ):
            target = stage / name
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(PORT / name, target)
        for item in lock["patches"] + lock["generated_headers"]:
            data = (stage / item["path"]).read_bytes().replace(b"\r\n", b"\n")
            if hashlib.sha256(data).hexdigest() != item["sha256"]:
                raise RuntimeError(f"Unexpected port contents: {item['path']}")
        shutil.copytree(stage, TARGET, dirs_exist_ok=True)
    print("Prepared build/acados. The acados submodule stays at its upstream commit.")


if __name__ == "__main__":
    main()
