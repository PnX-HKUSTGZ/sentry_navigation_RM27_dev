"""Prepare the derived RMUC2027 package without editing the Git archive."""

import hashlib
import json
from pathlib import Path
import sys
import xml.etree.ElementTree as ET


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def prepare(cache):
    reference = cache / "reference"
    bringup = reference / "src/pnx-launch/launch_bringup"
    cloud = bringup / "pcd/simulation/RMUC2027.pcd"
    manifest = json.loads(cloud.with_name("RMUC2027_manifest.json").read_text())
    model = Path("meshes/RM27_battlefield_collision/model.sdf")
    relative = Path("src/pnx-stimulation/rm_27_stimulation") / model
    original = reference / relative
    runtime = cache / "patched" / relative
    if sha(cloud) != manifest["pcd_sha256"]:
        raise ValueError("RMUC2027.pcd checksum mismatch")

    # The PCD predates the introduction of the 15 exact convex proxies.
    # Preserve its provenance and separately pin the runtime collision model.
    if sha(original) != "95ad1f003a2774fb6d762928a3de69e80e40197c5574e30657c192bed931891e":
        raise ValueError("Unexpected RMUC2027 collision model")
    for path, expected in manifest["source_asset_sha256"].items():
        if path != str(relative) and sha(reference / path) != expected:
            raise ValueError(f"Unexpected map source asset: {path}")

    # Both contacting surfaces contribute to Bullet's spinning friction.
    # The original field has no explicit torsional coefficient (SDF default 1).
    # Preserve every mesh, pose, sliding coefficient and collision margin.
    tree = ET.parse(runtime)
    surfaces = tree.findall(".//collision/surface/friction")
    if len(surfaces) != len(tree.findall(".//collision")):
        raise ValueError("Missing field friction surface")
    for surface in surfaces:
        torsion = ET.SubElement(surface, "torsional")
        ET.SubElement(torsion, "coefficient").text = "0"
    tree.write(runtime, encoding="utf-8", xml_declaration=True)
    # Never relabel the historical PCD input as if the cloud had been rebuilt.
    metadata = {
        "simulation": cache.name,
        "pcd_sha256": sha(cloud),
        "collision_model": str(relative),
        "pcd_source_collision_sha256": manifest["source_asset_sha256"][str(relative)],
        "frozen_collision_sha256": sha(original),
        "runtime_source_collision_sha256": sha(runtime),
        "surfaces": len(surfaces),
    }
    target = cache / "patched" / cloud.relative_to(reference).with_name("RMUC2027_runtime.json")
    target.write_text(json.dumps(metadata, indent=2) + "\n")


if __name__ == "__main__":
    prepare(Path(sys.argv[1]))
