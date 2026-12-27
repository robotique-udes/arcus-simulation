"""Export the RoboRacer car (MuJoCo vehicle model) as a URDF for RViz.

Runs in the sim's uv environment (needs mujoco + roboracer_sim):

    uv run --directory <roboracer_sim> python urdf_export.py --out-dir DIR

Writes DIR/car.urdf and DIR/meshes/*.stl. Meshes are written from the *compiled*
model, because MuJoCo re-centres every mesh at compile time and moves the geom
to compensate; the original STL files would sit in the wrong place.

Links follow the MuJoCo bodies under ``chassis``. The root link ``base_link`` is
the XML's ``base_link`` site (rear axle), the frame the bridge uses for odom; the
chassis body hangs off it as link ``chassis`` through a fixed joint. Joint names are the MuJoCo
joint names, the same ones the bridge publishes on /joint_states, so
robot_state_publisher animates steering, suspension and wheel spin.
"""

from __future__ import annotations

import argparse
import math
import os
import struct
import sys
from xml.sax.saxutils import quoteattr

import numpy as np

VISUAL_GROUP = 2  # vehicle.xml puts visual-only geoms in group 2, collision in 3


def quat_wxyz_to_rpy(q: np.ndarray) -> tuple[float, float, float]:
    """URDF rpy (R = Rz(yaw) Ry(pitch) Rx(roll)), safe at pitch = +-90 deg."""
    r = quat_to_mat(q)
    pitch = math.atan2(-r[2, 0], math.hypot(r[0, 0], r[1, 0]))
    if math.hypot(r[0, 0], r[1, 0]) > 1e-9:
        roll = math.atan2(r[2, 1], r[2, 2])
        yaw = math.atan2(r[1, 0], r[0, 0])
    else:  # gimbal lock: only roll -+ yaw is defined; put it all in yaw
        roll = 0.0
        yaw = math.atan2(-r[0, 1], r[1, 1])
    return roll, pitch, yaw


def quat_to_mat(q: np.ndarray) -> np.ndarray:
    w, x, y, z = (float(v) for v in q)
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )


def fmt(v) -> str:
    return " ".join(f"{float(c):.6g}" for c in v)


def write_stl(path: str, verts: np.ndarray, faces: np.ndarray) -> None:
    tri = verts[faces]  # (F, 3, 3)
    n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12)
    rec = np.zeros(len(faces), dtype=[("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])
    rec["n"], rec["v"] = n, tri
    with open(path, "wb") as f:
        f.write(b"roboracer car mesh".ljust(80, b"\0"))
        f.write(struct.pack("<I", len(faces)))
        f.write(rec.tobytes())


def export(
    model,
    out_dir: str,
    root_body: str = "chassis",
    root_link: str = "base_link",
    mesh_uri: str | None = None,
) -> str:
    """Write the URDF. ``root_link`` is the ``root_link`` site of ``root_body`` if it
    has one (the body becomes link ``root_body``), else the body origin itself.
    ``mesh_uri`` (e.g. ``package://arcus_description/meshes/car``) replaces the
    absolute ``file://`` paths of the meshes, for a URDF that is committed and shared."""
    import mujoco

    mesh_dir = os.path.join(out_dir, "meshes")
    os.makedirs(mesh_dir, exist_ok=True)

    def name(kind, i, fallback):
        return mujoco.mj_id2name(model, kind, i) or fallback

    root = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, root_body)
    if root < 0:
        raise ValueError(f"body '{root_body}' not found")
    bodies = [root] + [
        b for b in range(model.nbody) if b != root and _has_ancestor(model, b, root)
    ]
    site = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, root_link)
    root_site = site if site >= 0 and int(model.site_bodyid[site]) == root else None
    root_name = root_body if root_site is not None else root_link
    link_names = {
        b: root_name if b == root else name(mujoco.mjtObj.mjOBJ_BODY, b, f"body_{b}") for b in bodies
    }

    # Where each link frame sits inside its body: at the body's joint pivot (URDF
    # joints rotate about the child link origin).
    pivot = {b: np.zeros(3) for b in bodies}
    body_joint = {}
    for b in bodies:
        if b == root:
            continue
        jids = [j for j in range(model.njnt) if model.jnt_bodyid[j] == b]
        if len(jids) > 1:
            print(f"[urdf_export] body {link_names[b]} has {len(jids)} joints; using the first", file=sys.stderr)
        if jids:
            body_joint[b] = jids[0]
            pivot[b] = np.array(model.jnt_pos[jids[0]], dtype=np.float64)

    written_meshes: dict[int, str] = {}
    out = ['<?xml version="1.0"?>', '<robot name="roboracer_car">']
    if root_site is not None:
        # base_link = the site; the chassis body sits at the inverse of its offset.
        r = quat_to_mat(model.site_quat[root_site])
        xyz = -r.T @ np.asarray(model.site_pos[root_site], dtype=np.float64)
        q_inv = np.asarray(model.site_quat[root_site], dtype=np.float64) * [1, -1, -1, -1]
        out += [
            f"  <link name={quoteattr(root_link)}/>",
            f"  <joint name={quoteattr(root_name + '_fixed')} type=\"fixed\">\n"
            f"    <parent link={quoteattr(root_link)}/>\n"
            f"    <child link={quoteattr(root_name)}/>\n"
            f'    <origin xyz="{fmt(xyz)}" rpy="{fmt(quat_wxyz_to_rpy(q_inv))}"/>\n'
            "  </joint>",
        ]
    for b in bodies:
        out.append(f"  <link name={quoteattr(link_names[b])}>")
        for g in range(model.ngeom):
            if model.geom_bodyid[g] != b or model.geom_group[g] != VISUAL_GROUP:
                continue
            gtype = model.geom_type[g]
            size = model.geom_size[g]
            if gtype == mujoco.mjtGeom.mjGEOM_MESH:
                mid = int(model.geom_dataid[g])
                if mid not in written_meshes:
                    va, vn = model.mesh_vertadr[mid], model.mesh_vertnum[mid]
                    fa, fn = model.mesh_faceadr[mid], model.mesh_facenum[mid]
                    mname = name(mujoco.mjtObj.mjOBJ_MESH, mid, f"mesh_{mid}")
                    path = os.path.join(mesh_dir, f"{mname}.stl")
                    write_stl(path, model.mesh_vert[va : va + vn], model.mesh_face[fa : fa + fn])
                    written_meshes[mid] = path
                uri = (
                    f"{mesh_uri.rstrip('/')}/{os.path.basename(written_meshes[mid])}"
                    if mesh_uri
                    else f"file://{written_meshes[mid]}"
                )
                geom = f'<mesh filename="{uri}"/>'
            elif gtype == mujoco.mjtGeom.mjGEOM_BOX:
                geom = f'<box size="{fmt(2 * size)}"/>'
            elif gtype == mujoco.mjtGeom.mjGEOM_SPHERE:
                geom = f'<sphere radius="{size[0]:.6g}"/>'
            elif gtype in (mujoco.mjtGeom.mjGEOM_CYLINDER, mujoco.mjtGeom.mjGEOM_CAPSULE):
                geom = f'<cylinder radius="{size[0]:.6g}" length="{2 * size[1]:.6g}"/>'
            else:
                continue
            matid = int(model.geom_matid[g])
            rgba = model.mat_rgba[matid] if matid >= 0 else model.geom_rgba[g]
            if rgba[3] <= 0.0:
                continue
            xyz = np.asarray(model.geom_pos[g]) - pivot[b]
            out += [
                "    <visual>",
                f'      <origin xyz="{fmt(xyz)}" rpy="{fmt(quat_wxyz_to_rpy(model.geom_quat[g]))}"/>',
                f"      <geometry>{geom}</geometry>",
                f'      <material name="m{g}"><color rgba="{fmt(rgba)}"/></material>',
                "    </visual>",
            ]
        out.append("  </link>")

    for b in bodies:
        if b == root:
            continue
        parent = int(model.body_parentid[b])
        # Child link origin in the parent link frame (both shifted to their pivots).
        xyz = (
            np.asarray(model.body_pos[b])
            + quat_to_mat(model.body_quat[b]) @ pivot[b]
            - pivot[parent]
        )
        rpy = quat_wxyz_to_rpy(model.body_quat[b])
        j = body_joint.get(b)
        if j is None:
            jtype, jname, extra = "fixed", f"{link_names[b]}_fixed", ""
        else:
            jname = name(mujoco.mjtObj.mjOBJ_JOINT, j, f"joint_{j}")
            axis = f'    <axis xyz="{fmt(model.jnt_axis[j])}"/>\n'
            lo, hi = model.jnt_range[j]
            limited = bool(model.jnt_limited[j]) if hasattr(model, "jnt_limited") else hi > lo
            if model.jnt_type[j] == mujoco.mjtJoint.mjJNT_SLIDE:
                jtype = "prismatic"
                extra = axis + f'    <limit lower="{lo:.6g}" upper="{hi:.6g}" effort="100" velocity="10"/>\n'
            elif model.jnt_type[j] == mujoco.mjtJoint.mjJNT_HINGE and limited:
                jtype = "revolute"
                extra = axis + f'    <limit lower="{lo:.6g}" upper="{hi:.6g}" effort="100" velocity="10"/>\n'
            elif model.jnt_type[j] == mujoco.mjtJoint.mjJNT_HINGE:
                jtype, extra = "continuous", axis
            else:
                jtype, extra = "fixed", ""
        out.append(
            f"  <joint name={quoteattr(jname)} type=\"{jtype}\">\n"
            f"    <parent link={quoteattr(link_names[parent])}/>\n"
            f"    <child link={quoteattr(link_names[b])}/>\n"
            f'    <origin xyz="{fmt(xyz)}" rpy="{fmt(rpy)}"/>\n'
            f"{extra}  </joint>"
        )
    out.append("</robot>")
    urdf = "\n".join(out) + "\n"
    with open(os.path.join(out_dir, "car.urdf"), "w") as f:
        f.write(urdf)
    return urdf


def _has_ancestor(model, b: int, root: int) -> bool:
    while b != 0:
        b = int(model.body_parentid[b])
        if b == root:
            return True
    return False


def main(argv: list[str] | None = None) -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--out-dir", required=True)
    parser.add_argument("--track", default="flat_debug", help="any track; only the car is exported")
    parser.add_argument(
        "--mesh-uri",
        default=None,
        help="URI prefix for the meshes instead of file:// paths "
        "(arcus_description: package://arcus_description/meshes/car)",
    )
    args = parser.parse_args(argv)

    from roboracer_sim import load_track
    from roboracer_sim.model import load_mujoco_model
    from roboracer_sim.replay.teleop import resolve_track

    track = resolve_track(args.track)
    track = track if hasattr(track, "spawns") else load_track(track)
    model = load_mujoco_model(track=track)
    export(model, os.path.abspath(args.out_dir), mesh_uri=args.mesh_uri)
    print(f"[urdf_export] wrote {os.path.join(os.path.abspath(args.out_dir), 'car.urdf')}")


if __name__ == "__main__":
    main()
