"""Export the local Sentry V0.1 Isaac Sim demo and Python RL interface.

Run from the repository root with the original workstation alongside it:
    python3 tools/export_sentry_sim.py ../Sentry_Workstation Sentry_Sim

The output is an independent VS Code folder. Existing work is never replaced.
"""
import argparse
import hashlib
import json
from pathlib import Path
import shutil


MODEL = Path("import_xtA54g/RM2027_SENTRY_V0.1_PORTABLE")
STAGE = MODEL / "Sentry_V0.1_Complete.usda"
MODULES = (
    "__init__", "alignment", "backends", "ballistics", "deploy_diff_policy",
    "env", "isaac_backend", "newton_ballistics", "profiles", "tinympc", "vision_noise",
)


def export(source, output, interpreter):
    source = source.resolve(strict=True)
    if output.exists() or output.is_symlink():
        raise FileExistsError(output)
    if output.resolve().is_relative_to(source):
        raise ValueError("Choose an output folder outside the source workstation")

    files = [Path("isaac_ball_demo.py"), Path("sim_ball_trajectory.py")]
    files.extend(Path("gimbal_rl") / f"{name}.py" for name in MODULES)
    for path in files:
        compile((source / path).read_bytes(), str(path), "exec")

    # Keep the complete layer hierarchy referenced by the original stage.
    manifest = (source / MODEL / "SHA256SUMS.txt").read_text()
    layers = set()
    for row in manifest.splitlines():
        digest, relative = row.split(maxsplit=1)
        path = Path(relative)
        if path.is_absolute() or ".." in path.parts:
            raise ValueError(path)
        if MODEL / path != STAGE and path.parts[0] not in {"assets", "config"}:
            continue
        with (source / MODEL / path).open("rb") as stream:
            if hashlib.file_digest(stream, "sha256").hexdigest() != digest:
                raise ValueError(f"Model checksum mismatch for {path}")
        layers.add(MODEL / path)
    if STAGE not in layers or not any(p.is_relative_to(MODEL / "assets") for p in layers):
        raise ValueError("Incomplete Sentry model manifest")

    output.mkdir()
    try:
        (output / ".gitignore").write_text("*\n")
        for path in files + sorted(layers):
            dest = output / path
            dest.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(source / path, dest)

        vscode = output / ".vscode"
        vscode.mkdir()
        settings = {"python.defaultInterpreterPath": str(interpreter)}
        launch = {
            "version": "0.2.0",
            "configurations": [{
                "name": "Isaac Sim · Sentry V0.1",
                "type": "debugpy",
                "request": "launch",
                "python": str(interpreter),
                "cwd": "${workspaceFolder}",
                "program": "${workspaceFolder}/isaac_ball_demo.py",
                "args": [str(STAGE)],
                "console": "integratedTerminal",
                "env": {"PYTHONDONTWRITEBYTECODE": "1"},
            }],
        }
        for name, data in (("settings", settings), ("launch", launch)):
            (vscode / f"{name}.json").write_text(json.dumps(data, indent=2, ensure_ascii=False) + "\n")
    except BaseException:
        shutil.rmtree(output)
        raise
    print(f"{output}: {len(files)} Python files, {len(layers)} model and config files")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--python", type=Path, default=Path.home() /
                        "RoboMaster/toolchains/isaac601_lab_beta2p1/env/bin/python")
    args = parser.parse_args()
    if not args.python.is_file():
        parser.error("Specify the Isaac Sim interpreter with --python")
    export(args.source, args.output, args.python.absolute())
