#!/usr/bin/env python3
"""Extract, align, and decimate neck & head STL meshes from CAD export into robot2.

Source CAD:
  ros2_ws/src/robot_description/models/全身带头2/meshes/{waist_roll.STL, Empty_Link.STL}
Reference chest mesh (to separate newly added neck/servo assembly from existing chest):
  ros2_ws/src/robot_description/models/robot2/meshes/visual/native/waist_roll.STL

Coordinate convention:
  In waist_roll local frame (+X left, +Y up, +Z forward):
    - Sphere 1 center (neck_yaw pivot):   (0.0, 0.320779, -0.063500) m
    - Sphere 2 center (neck_pitch pivot): (0.0, 0.336529, -0.063500) m  (+0.015750 m)
    - Sphere 3 center (neck_roll pivot):  (0.0, 0.352279, -0.063500) m  (+0.015750 m)
  In neck_*_link frames (+X forward, +Y left, +Z up; aligned with world neutral):
    p_neck = [p_wr.z - (-0.0635), p_wr.x, p_wr.y - Y_pivot]
"""

from __future__ import annotations

import hashlib
import json
import math
from pathlib import Path
import numpy as np
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import connected_components
from scipy.spatial import cKDTree
import trimesh
import vtk
from vtk.util import numpy_support

PKG_ROOT = Path(__file__).resolve().parents[3]
CAD_DIR = PKG_ROOT / "models" / "全身带头2"
OLD_WR_STL = Path(__file__).resolve().parents[1] / "meshes" / "visual" / "native" / "waist_roll.STL"
NEW_WR_STL = CAD_DIR / "meshes" / "waist_roll.STL"
HEAD_STL = CAD_DIR / "meshes" / "Empty_Link.STL"
OUT_DIR = Path(__file__).resolve().parents[1] / "meshes"
META_PATH = Path(__file__).resolve().parents[1] / "config" / "neck_assets.json"

# Exact sphere-fitted pivots in waist_roll frame (meters)
SPHERE_AXIS_X = 0.0
SPHERE_AXIS_Z = -0.0635
SPHERE_Y = (0.320779, 0.336529, 0.352279)  # neck_yaw, neck_pitch, neck_roll
NECK_LAYER_STEP = 0.01575

# Head joint transform in CAD waist_roll frame (from 全身带头2.urdf joint 'tou')
HEAD_ORIGIN_XYZ = np.array([9.90132513727508e-5, 0.372499999737375, -0.0597431276426493])
HEAD_ORIGIN_RPY = np.array([1.5707963267949, 0.0, -3.14159265357843])

# Authoritative geometry-scaled head inertial in neck_head_link frame (aligned with sync_robot2_assets.py).
# Raw SolidWorks CAD export inertia below (~2.6 cm gyration radius) underestimates the 18x14x21 cm head shell.
HEAD_AUTHORITATIVE_INERTIAL = {
    "source": "geometry_scaled_to_cad_mass",
    "note": (
        "Authoritative geometry-scaled inertial synced with tools/sync_robot2_assets.py "
        "(gyration radius ~6.3 cm matching 18x14x21 cm head shell; raw CAD export inertia was ~2.6 cm and is archived below)."
    ),
    "mass": 0.903942,
    "com": [0.028083, 4.8e-05, 0.116425],
    "inertia": {
        "ixx": 0.003547038,
        "ixy": 6.79e-07,
        "ixz": 3.2202e-05,
        "iyy": 0.004235297,
        "iyz": -1.684e-06,
        "izz": 0.002560646,
    },
}

# Raw head inertial from CAD (Empty_Link in 全身带头2.urdf), archived for provenance.
HEAD_CAD_MASS = 0.903941736048803
HEAD_CAD_COM = np.array([0.00013116950518599, 0.0371923217617756, 0.0935267603519757])
HEAD_CAD_INERTIA = np.array([
    [0.000624301323441061, 3.45324459295733e-7, -1.4992965884449e-7],
    [3.45324459295733e-7, 0.000901571146461983, 8.07240105088212e-5],
    [-1.4992965884449e-7, 8.07240105088212e-5, 0.000755605990917247],
])


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def rpy_to_mat(rpy: np.ndarray) -> np.ndarray:
    r, p, y = rpy
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    rx = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]])
    ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]])
    rz = np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]])
    return rz @ ry @ rx


# Rotation from waist_roll frame to neck_*_link frame:
# p_neck = R_nb_wr @ (p_wr - pivot_wr)
# Matches waist_roll_to_neck_base rpy=(-pi/2, -pi/2, 0)^T
R_NB_WR = np.array([
    [0.0, 0.0, 1.0],
    [1.0, 0.0, 0.0],
    [0.0, 1.0, 0.0],
])


def wr_to_neck(pts_wr: np.ndarray, pivot_y: float) -> np.ndarray:
    origin_wr = np.array([SPHERE_AXIS_X, pivot_y, SPHERE_AXIS_Z])
    return (pts_wr - origin_wr) @ R_NB_WR.T


def split_components(mesh: trimesh.Trimesh) -> tuple[int, np.ndarray, np.ndarray]:
    n_v = len(mesh.vertices)
    f = mesh.faces
    rows = np.concatenate([f[:, 0], f[:, 1], f[:, 2]])
    cols = np.concatenate([f[:, 1], f[:, 2], f[:, 0]])
    adj = csr_matrix((np.ones(len(rows), dtype=np.int8), (rows, cols)), shape=(n_v, n_v))
    n_comp, v_labels = connected_components(adj, directed=False)
    f_labels = v_labels[f[:, 0]]
    return n_comp, v_labels, f_labels


def extract_submesh(mesh: trimesh.Trimesh, face_mask: np.ndarray) -> trimesh.Trimesh:
    faces = mesh.faces[face_mask]
    uniq_v, inv = np.unique(faces, return_inverse=True)
    new_verts = mesh.vertices[uniq_v]
    new_faces = inv.reshape(-1, 3)
    return trimesh.Trimesh(vertices=new_verts, faces=new_faces, process=False)


def decimate_vtk(mesh: trimesh.Trimesh, target_faces: int) -> trimesh.Trimesh:
    if len(mesh.faces) <= target_faces:
        return mesh
    poly = vtk.vtkPolyData()
    pts = vtk.vtkPoints()
    pts.SetData(numpy_support.numpy_to_vtk(np.ascontiguousarray(mesh.vertices, dtype=np.float64), deep=True))
    poly.SetPoints(pts)

    n_f = len(mesh.faces)
    cells_arr = np.empty((n_f, 4), dtype=np.int64)
    cells_arr[:, 0] = 3
    cells_arr[:, 1:] = mesh.faces
    vtk_cells = vtk.vtkCellArray()
    vtk_cells.SetCells(n_f, numpy_support.numpy_to_vtkIdTypeArray(cells_arr.ravel(), deep=True))
    poly.SetPolys(vtk_cells)

    # Clean duplicate vertices first
    cleaner = vtk.vtkCleanPolyData()
    cleaner.SetInputData(poly)
    cleaner.SetTolerance(1e-6)
    cleaner.Update()

    cleaned_faces = cleaner.GetOutput().GetNumberOfCells()
    reduction = max(0.0, min(0.995, 1.0 - target_faces / max(1, cleaned_faces)))

    dec = vtk.vtkQuadricDecimation()
    dec.SetInputConnection(cleaner.GetOutputPort())
    dec.SetTargetReduction(reduction)
    dec.VolumePreservationOn()
    dec.Update()

    out = dec.GetOutput()
    out_pts = numpy_support.vtk_to_numpy(out.GetPoints().GetData())
    out_cells = numpy_support.vtk_to_numpy(out.GetPolys().GetData()).reshape(-1, 4)[:, 1:4]
    return trimesh.Trimesh(vertices=out_pts, faces=out_cells, process=False)


def surface_error_mm(src: trimesh.Trimesh, dst: trimesh.Trimesh, sample_n: int = 20000) -> dict[str, float]:
    rng = np.random.default_rng(42)
    idx_s = rng.choice(len(src.vertices), size=min(sample_n, len(src.vertices)), replace=False)
    tree_d = cKDTree(dst.vertices)
    d_sd, _ = tree_d.query(src.vertices[idx_s])
    idx_d = rng.choice(len(dst.vertices), size=min(sample_n, len(dst.vertices)), replace=False)
    tree_s = cKDTree(src.vertices)
    d_ds, _ = tree_s.query(dst.vertices[idx_d])
    return {
        "src_to_dst_med_mm": round(float(np.median(d_sd)) * 1000.0, 4),
        "src_to_dst_p95_mm": round(float(np.percentile(d_sd, 95)) * 1000.0, 4),
        "dst_to_src_med_mm": round(float(np.median(d_ds)) * 1000.0, 4),
        "dst_to_src_p95_mm": round(float(np.percentile(d_ds, 95)) * 1000.0, 4),
    }


def compute_head_inertial_in_neck_roll() -> dict:
    # Transform Empty_Link CAD inertial into neck_head_link frame (pivot = SPHERE_Y[2])
    r_wr_cad = rpy_to_mat(HEAD_ORIGIN_RPY)
    p_wr_com = r_wr_cad @ HEAD_CAD_COM + HEAD_ORIGIN_XYZ
    p_nh_com = wr_to_neck(p_wr_com[None, :], SPHERE_Y[2])[0]

    r_nh_cad = R_NB_WR @ r_wr_cad
    inertia_nh = r_nh_cad @ HEAD_CAD_INERTIA @ r_nh_cad.T
    eigs = np.linalg.eigvalsh(inertia_nh)
    assert eigs[0] > 0 and eigs[0] + eigs[1] >= eigs[2], f"Invalid inertia eigenvalues: {eigs}"
    return {
        "mass": round(float(HEAD_CAD_MASS), 6),
        "com": [round(float(x), 6) for x in p_nh_com],
        "inertia": {
            "ixx": float(f"{inertia_nh[0, 0]:.8e}"),
            "ixy": float(f"{inertia_nh[0, 1]:.8e}"),
            "ixz": float(f"{inertia_nh[0, 2]:.8e}"),
            "iyy": float(f"{inertia_nh[1, 1]:.8e}"),
            "iyz": float(f"{inertia_nh[1, 2]:.8e}"),
            "izz": float(f"{inertia_nh[2, 2]:.8e}"),
        },
    }


def main() -> None:
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    print(f"Loading {OLD_WR_STL.name}, {NEW_WR_STL.name}, {HEAD_STL.name} ...")
    old_wr = trimesh.load(OLD_WR_STL, force="mesh")
    new_wr = trimesh.load(NEW_WR_STL, force="mesh")
    head_cad = trimesh.load(HEAD_STL, force="mesh")

    n_comp, v_labels, f_labels = split_components(new_wr)
    old_tree = cKDTree(old_wr.vertices)
    v_dists, _ = old_tree.query(new_wr.vertices)

    # Classify connected components of new waist_roll into:
    # - existing chest (ignored, already provided by robot2/meshes/visual/native/waist_roll.STL)
    # - neck_base (servo bay, cable brackets, back plate, neck socket base)
    # - neck_yaw_link (sphere 1 + middle ring 1)
    # - neck_pitch_link (sphere 2 + middle ring 2)
    # - neck_upper (sphere 3 + upper head mount plate)
    groups: dict[str, list[int]] = {
        "neck_base": [],
        "neck_yaw_link": [],
        "neck_pitch_link": [],
        "neck_upper": [],
    }
    for cid in range(n_comp):
        vmask = v_labels == cid
        if not np.any(vmask):
            continue
        verts = new_wr.vertices[vmask]
        med_old_mm = float(np.median(v_dists[vmask])) * 1000.0
        ymin_mm = float(verts[:, 1].min()) * 1000.0
        ymax_mm = float(verts[:, 1].max()) * 1000.0
        if med_old_mm <= 0.5 and ymax_mm <= 235.0:
            continue  # existing chest component

        if ymin_mm < 315.0:
            groups["neck_base"].append(cid)
        elif ymin_mm < 330.0:
            groups["neck_yaw_link"].append(cid)
        elif ymin_mm < 346.0:
            groups["neck_pitch_link"].append(cid)
        else:
            groups["neck_upper"].append(cid)

    for k, cids in groups.items():
        print(f"  group {k:16s}: {len(cids):2d} components")
    assert len(groups["neck_yaw_link"]) == 2, groups["neck_yaw_link"]
    assert len(groups["neck_pitch_link"]) == 2, groups["neck_pitch_link"]
    assert len(groups["neck_upper"]) == 2, groups["neck_upper"]

    report = {
        "source_cad": {
            "waist_roll_stl": str(NEW_WR_STL.relative_to(PKG_ROOT)),
            "waist_roll_sha256": sha256_file(NEW_WR_STL),
            "head_stl": str(HEAD_STL.relative_to(PKG_ROOT)),
            "head_sha256": sha256_file(HEAD_STL),
        },
        "pivots_in_waist_roll_m": {
            "neck_base": [SPHERE_AXIS_X, SPHERE_Y[0], SPHERE_AXIS_Z],
            "neck_yaw": [SPHERE_AXIS_X, SPHERE_Y[0], SPHERE_AXIS_Z],
            "neck_pitch": [SPHERE_AXIS_X, SPHERE_Y[1], SPHERE_AXIS_Z],
            "neck_roll": [SPHERE_AXIS_X, SPHERE_Y[2], SPHERE_AXIS_Z],
        },
        "head_inertial_in_neck_head_link": dict(HEAD_AUTHORITATIVE_INERTIAL),
        "head_inertial_raw_cad": compute_head_inertial_in_neck_roll(),
        "meshes": {},
    }

    specs = [
        ("neck_base.STL", "neck_base", SPHERE_Y[0], 20000),
        ("neck_yaw_link.STL", "neck_yaw_link", SPHERE_Y[0], 10000),
        ("neck_pitch_link.STL", "neck_pitch_link", SPHERE_Y[1], 10000),
        ("neck_upper.STL", "neck_upper", SPHERE_Y[2], 10000),
    ]
    for fname, gname, pivot_y, max_faces in specs:
        fmask = np.isin(f_labels, groups[gname])
        sub = extract_submesh(new_wr, fmask)
        sub.vertices = wr_to_neck(sub.vertices, pivot_y)
        src_faces = len(sub.faces)
        out_mesh = decimate_vtk(sub, max_faces)
        out_path = OUT_DIR / fname
        out_mesh.export(out_path)
        err = surface_error_mm(sub, out_mesh) if src_faces > max_faces else {"exact": 0.0}
        report["meshes"][fname] = {
            "source_faces": src_faces,
            "output_faces": len(out_mesh.faces),
            "size_kb": round(out_path.stat().st_size / 1024.0, 1),
            "bounds_mm": np.round(out_mesh.bounds * 1000.0, 2).tolist(),
            "error": err,
        }
        print(f"  wrote {fname:20s}: {src_faces:7d} -> {len(out_mesh.faces):6d} faces ({out_path.stat().st_size/1024:.1f} KB) err={err}")

    # Transform head Empty_Link.STL into neck_head_link frame (pivot = SPHERE_Y[2])
    r_wr_head = rpy_to_mat(HEAD_ORIGIN_RPY)
    head_wr_verts = head_cad.vertices @ r_wr_head.T + HEAD_ORIGIN_XYZ
    head_nh_verts = wr_to_neck(head_wr_verts, SPHERE_Y[2])
    head_nh = trimesh.Trimesh(vertices=head_nh_verts, faces=head_cad.faces, process=False)

    # Hierarchical visual decimation for head:
    # Keep outer skull shell (diag >= 150 mm) at high fidelity, decimate visible structural parts
    # (25 mm <= diag < 150 mm), and drop tiny hidden internal fasteners (diag < 25 mm).
    h_nc, h_vl, h_fl = split_components(head_nh)
    shell_cids, struct_cids = [], []
    for cid in range(h_nc):
        vm = h_vl == cid
        if not np.any(vm):
            continue
        pts = head_nh.vertices[vm]
        diag_mm = float(np.linalg.norm(pts.max(axis=0) - pts.min(axis=0))) * 1000.0
        if diag_mm >= 150.0:
            shell_cids.append(cid)
        elif diag_mm >= 25.0:
            struct_cids.append(cid)
    shell_mesh = extract_submesh(head_nh, np.isin(h_fl, shell_cids))
    struct_mesh = extract_submesh(head_nh, np.isin(h_fl, struct_cids))
    shell_dec = decimate_vtk(shell_mesh, 30000)
    struct_dec = decimate_vtk(struct_mesh, 25000)
    head_vis = trimesh.util.concatenate([shell_dec, struct_dec])
    head_vis_path = OUT_DIR / "head.STL"
    head_vis.export(head_vis_path)
    err_vis = surface_error_mm(shell_mesh, shell_dec)
    report["meshes"]["head.STL"] = {
        "source_faces": len(head_nh.faces),
        "shell_source_faces": len(shell_mesh.faces),
        "shell_output_faces": len(shell_dec.faces),
        "struct_source_faces": len(struct_mesh.faces),
        "struct_output_faces": len(struct_dec.faces),
        "output_faces": len(head_vis.faces),
        "size_kb": round(head_vis_path.stat().st_size / 1024.0, 1),
        "bounds_mm": np.round(head_vis.bounds * 1000.0, 2).tolist(),
        "shell_error": err_vis,
    }
    print(f"  wrote {'head.STL':20s}: {len(head_nh.faces):7d} -> {len(head_vis.faces):6d} faces ({head_vis_path.stat().st_size/1024:.1f} KB) shell_err={err_vis}")

    # Collision head mesh (convex hull, lightweight & safe for physics/collision)
    head_col = head_vis.convex_hull
    head_col_path = OUT_DIR / "head_collision.STL"
    head_col.export(head_col_path)
    report["meshes"]["head_collision.STL"] = {
        "output_faces": len(head_col.faces),
        "size_kb": round(head_col_path.stat().st_size / 1024.0, 1),
        "bounds_mm": np.round(head_col.bounds * 1000.0, 2).tolist(),
    }
    print(f"  wrote {'head_collision.STL':20s}: {len(head_col.faces):6d} faces ({head_col_path.stat().st_size/1024:.1f} KB)")

    META_PATH.write_text(json.dumps(report, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    print(f"Wrote metadata to {META_PATH}")


if __name__ == "__main__":
    main()
