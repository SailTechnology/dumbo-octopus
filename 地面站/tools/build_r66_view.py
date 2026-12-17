"""Build the offline, wristless comparison mesh in body axes (+X eyes, +Y left, +Z up)."""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np

WEB = Path(__file__).resolve().parents[1] / "web"
BATCH = WEB.parents[1] / "tools/a55_batch"
SURFACE_SHA = "c5c9cdedcc65e2bbf3567c8b71163bfa8c75304b269748635b929299047d1613"


def read(path):
    return json.loads(path.read_text(encoding="utf-8-sig"))


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def rotation(axis, angle):
    x, y, z = axis
    cross = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + np.sin(angle)*cross + (1-np.cos(angle))*(cross @ cross)


def build(surface):
    geometry = read(BATCH / "r66_geometry.json")
    reference = next((p for p in (BATCH / "frozen").rglob("kinematic_reference.json")
                      if sha(p) == geometry["reference_sha256"]), None)
    if sha(surface) != SURFACE_SHA or reference is None:
        raise ValueError("R66 surface or kinematic reference mismatch")
    ref = read(reference)
    model = read(WEB / "model.json")
    bindings = read(WEB / "kinematics.json")["groups"]
    vertices = np.fromfile(WEB / "model.bin", dtype="<f4").reshape(-1, 6)
    with np.load(surface) as data:
        plate = data["surface_mm"][data["faces"]].reshape(-1, 3)
        rim = np.column_stack((data["ring0"], np.full(len(data["ring0"]), .5)))
    transforms = {"base": (np.eye(3), np.zeros(3))}
    joints = {}
    # Apply saved-to-neutral offsets once, including the A parent of each B hinge.
    for name, angle in zip(ref["joint_order"], ref["joint_offsets_rad"]):
        joint = ref["joints_saved"][name]
        parent, shift = transforms[joint["parent"]]
        pivot = 1000 * np.array(joint["origin_m"])
        axis = np.array(joint["axis"])
        rot = rotation(axis, angle)
        transforms[name] = (parent @ rot, parent @ (pivot - rot @ pivot) + shift)
        joints[name] = dict(origin=(parent @ pivot + shift).round(7).tolist(),
                            axis=(parent @ axis).round(9).tolist(), parent=joint["parent"])
    output = bytearray()
    groups = []

    def append(kind, name, xyz):
        r, t = transforms[name]
        points = xyz @ r.T + t
        groups.append(dict(kind=kind, joint=name, offset=len(output), count=len(points)))
        output.extend(points.astype("<f4").tobytes())
        return points

    for part in model["groups"]:
        label = part["name"]
        name = bindings.get(label, "base")
        if label.startswith(("腕足", "鳍_A")):
            continue
        if name != "base":
            kind = "servo" if "PTK" in label else "hub"
        elif "灌封外形" in label:
            kind = "shell"
        elif "遮光罩" in label:
            kind = "eye"
        elif "一体承托围框" in label or "主体实心骨架" in label:
            kind = "frame"
        else:
            continue
        start = part["start"]
        append(kind, name, 1000 * vertices[start:start + part["count"], [2, 0, 1]])
    tips = []
    for mount in geometry["mounts"]:
        name = "B" + str(mount["side"])
        def saved(points):
            return points @ np.array(mount["rotation"]).T + 1000 * np.array(mount["origin_m"])
        points = append("fin", name, saved(plate))
        append("rim", name, saved(rim))
        r, t = transforms[name]
        tip = r @ saved(np.array(geometry["tip_local_mm"])) + t
        np.testing.assert_allclose(joints[name]["axis"], [0, 0, 1], atol=1e-7)
        np.testing.assert_allclose(tip, [0, -125.9 if name == "B1" else 125.9, 15.007], atol=.002)
        np.testing.assert_allclose(np.ptp(points, axis=0), [1, 66, 42], atol=.002)
        tips.append(tip.round(5).tolist())
    meta = dict(reference=ref["reference_id"], reference_sha256=sha(reference), surface_sha256=sha(surface),
                geometry_inventory_sha256=geometry["geometry_inventory_sha256"],
                body_sha256=sha(WEB / "model.bin"), units="mm", joints=joints, tips=tips, groups=groups)
    (WEB / "r66.bin").write_bytes(output)
    (WEB / "r66.json").write_text(json.dumps(meta, indent=2) + "\n", encoding="utf-8")
    print(len(output), "bytes, neutral tips (mm):", tips)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("surface", type=Path, help="r66_cfd_screen_20261216/R66.npz")
    build(parser.parse_args().surface)
