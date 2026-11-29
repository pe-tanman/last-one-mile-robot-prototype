#!/usr/bin/env python3
"""Fetch third-party robot models and open-source real-world assets into third_party/ (gitignored).

    python3 tools/fetch_assets.py            # everything
    python3 tools/fetch_assets.py --only unitree_mujoco gazebo_models

Every source is a plain `git clone --depth 1` (sparse where the repo is large). After fetching, the script
writes third_party/LICENSES.md and third_party/manifest.json with each source's license, commit and paths.
Nothing here is committed to this repo.
"""
from __future__ import annotations

import argparse
import json
import shutil
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
TP = ROOT / "third_party"

GAZEBO_MODELS = [
    "house_1", "house_2", "house_3", "suv", "hatchback", "hatchback_blue", "hatchback_red", "pickup",
    "oak_tree", "pine_tree", "person_standing", "person_walking", "mailbox", "first_2015_trash_can",
    "fire_hydrant", "lamp_post", "postbox", "cardboard_box", "construction_cone", "telephone_pole",
    "stop_sign", "asphalt_plane", "ground_plane",
]

# Scanned objects used as porch / walkway clutter and as package shapes.
SCANNED_OBJECTS_PREFIXES = ["Ecoforms", "Threshold", "Room_Essentials", "Sterilite", "Crayola", "Nike", "Reebok"]

SOURCES = {
    "unitree_mujoco": dict(
        url="https://github.com/unitreerobotics/unitree_mujoco.git",
        license="BSD-3-Clause",
        sparse=["unitree_robots/go2", "unitree_robots/b2", "LICENSE"],
        use="Go2 / B2 MJCF robot models and meshes",
    ),
    "gazebo_models": dict(
        url="https://github.com/osrf/gazebo_models.git",
        license="CC-BY-3.0 (repo LICENSE; per-model author in model.config)",
        sparse=GAZEBO_MODELS + ["LICENSE"],
        use="Textured houses, cars, trees, people, mailboxes, bins, street furniture",
    ),
    "mujoco_scanned_objects": dict(
        url="https://github.com/kevinzakka/mujoco_scanned_objects.git",
        license="MIT (repo code, Kevin Zakka); meshes CC-BY-4.0 (Google Scanned Objects)",
        sparse=None,  # filled at runtime from SCANNED_OBJECTS_PREFIXES (cone mode needs dir names)
        use="Real scanned household objects for porch/walkway clutter",
    ),
    "tls_textures": dict(
        url="https://github.com/itz019/tls-textures.git",
        license="CC0-1.0 (ambientCG)",
        sparse=None,
        use="PBR textures: sidewalk concrete, street asphalt, brick, plaster, painted metal",
    ),
    "abitaprima_assets": dict(
        url="https://github.com/nfranchetti-svg/abitaprima-assets.git",
        license="CC0-1.0 (Poly Haven, 1K)",
        sparse=None,
        use="PBR textures: grass, asphalt, concrete, pavement, cobblestone, stone tiles, wood planks, plaster",
    ),
}


def run(cmd, cwd=None):
    print("+", " ".join(cmd), flush=True)
    return subprocess.run(cmd, cwd=cwd, check=True, capture_output=True, text=True).stdout


def fetch(name: str, spec: dict, force: bool) -> dict:
    dest = TP / name
    if dest.exists() and force:
        shutil.rmtree(dest)
    if not dest.exists():
        if spec["sparse"] is None and name != "mujoco_scanned_objects":
            run(["git", "clone", "--depth", "1", "-q", spec["url"], str(dest)])
        else:
            run(["git", "clone", "--depth", "1", "-q", "--filter=blob:none", "--no-checkout", spec["url"], str(dest)])
            if name == "mujoco_scanned_objects":
                tree = run(["git", "ls-tree", "-d", "--name-only", "HEAD", "models/"], cwd=dest).split()
                pick = [p for p in tree if any(Path(p).name.startswith(px) for px in SCANNED_OBJECTS_PREFIXES)]
                paths = pick[:120] + ["LICENSE"]
            else:
                paths = spec["sparse"]
            run(["git", "sparse-checkout", "set", "--no-cone", *paths], cwd=dest)
            run(["git", "checkout", "-q"], cwd=dest)
    commit = run(["git", "rev-parse", "HEAD"], cwd=dest).strip()
    size_mb = sum(f.stat().st_size for f in dest.rglob("*") if f.is_file() and ".git" not in f.parts) / 1e6
    return dict(name=name, url=spec["url"], license=spec["license"], commit=commit,
                path=str(dest.relative_to(ROOT)), size_mb=round(size_mb, 1), use=spec["use"])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--only", nargs="*", default=None)
    ap.add_argument("--force", action="store_true")
    a = ap.parse_args()
    TP.mkdir(exist_ok=True)
    manifest_path = TP / "manifest.json"
    manifest = json.loads(manifest_path.read_text()) if manifest_path.exists() else {}
    failed = []
    for name, spec in SOURCES.items():
        if a.only and name not in a.only:
            continue
        try:
            manifest[name] = fetch(name, spec, a.force)
        except subprocess.CalledProcessError as e:
            print(f"!! {name} failed: {e.stderr.strip()[:300]}", file=sys.stderr)
            failed.append(name)
    manifest_path.write_text(json.dumps(manifest, indent=2))
    lines = ["# Third-party assets (fetched by tools/fetch_assets.py, not committed)", "",
             "| Source | License | Commit | Size MB | Used for |", "|---|---|---|---|---|"]
    for m in manifest.values():
        lines.append(f"| [{m['name']}]({m['url']}) | {m['license']} | `{m['commit'][:10]}` | {m['size_mb']} | {m['use']} |")
    lines += ["", "CC-BY sources require attribution when renders or derived assets are published.",
              "Per-model authors for gazebo_models are in each model's model.config."]
    (TP / "LICENSES.md").write_text("\n".join(lines) + "\n")
    print((TP / "LICENSES.md").read_text())
    if failed:
        sys.exit(f"failed: {failed}")


if __name__ == "__main__":
    main()
