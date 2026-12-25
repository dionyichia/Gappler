"""Downloads the furniture models the homes use into worlds/models/ (not in git, about 20 MB). Stdlib only.

    python3 nav/robot_sim/scripts/fetch_furniture.py

Sources, pinned so every machine gets the same shapes (listed and checksummed in config/furniture.json):
- AWS RoboMaker Small House World, branch ros2, licence MIT-0.
- OpenRobotics "Toilet" version 2 from Gazebo Fuel, licence CC BY 4.0 (credit: Open Robotics).
"""
import hashlib
import io
import json
from pathlib import Path
import urllib.request
import zipfile

ROBOT_SIM = Path(__file__).resolve().parents[1]
MODELS = ROBOT_SIM / "worlds/models"
MANIFEST = ROBOT_SIM / "config/furniture.json"


def blob_sha(data: bytes) -> str:
    """The id git gives a file, which is what the GitHub file list reports."""
    return hashlib.sha1(b"blob %d\0" % len(data) + data).hexdigest()


def get(url: str) -> bytes:
    with urllib.request.urlopen(url, timeout=60) as reply:
        return reply.read()


def save(path: Path, data: bytes) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(data)


def main() -> None:
    manifest = json.loads(MANIFEST.read_text())
    aws = manifest["aws"]
    for path, sha in aws["files"].items():
        target = MODELS / path.replace("aws_robomaker_residential_", "")
        if target.is_file() and blob_sha(target.read_bytes()) == sha:
            continue
        data = get(f"https://raw.githubusercontent.com/{aws['repo']}/{aws['commit']}/models/{path}")
        if blob_sha(data) != sha:
            raise SystemExit(f"{path}: not the pinned file")
        save(target, data)
    toilet = manifest["toilet"]
    if not all((MODELS / "Toilet" / name).is_file() for name in toilet["files"]):
        archive = zipfile.ZipFile(io.BytesIO(get(toilet["url"])))
        for name, sha in toilet["files"].items():  # only the named files are unpacked
            data = archive.read(name)
            if blob_sha(data) != sha:
                raise SystemExit(f"toilet {name}: not the pinned file")
            save(MODELS / "Toilet" / name, data)
    print(f"furniture models are in {MODELS}")


if __name__ == "__main__":
    main()
