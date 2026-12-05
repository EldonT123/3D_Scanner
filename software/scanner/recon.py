"""Reconstruction: scan folder -> mesh, with no hardware attached.

1. Table angle per frame: the rim-tag angle where tags were seen; elsewhere the servo angle plus the
   tag-servo offset measured on the other frames. The tag-servo spread is reported as a cross-check.
2. Camera pose in the object frame: T_O_C = Rz(-theta) @ T_T_C(tilt).
3. Depth outside the plate cylinder (the plate, rim, backdrop, arm) is blanked before fusion.
4. Open3D TSDF fusion, marching cubes, keep the largest connected piece. Output in mm, object frame.
"""
import json
from pathlib import Path

import cv2
import numpy as np
import open3d as o3d

from .calib import Calibration
from .geometry import apply, inv_T, rot_z
from .markers import angle_residuals


def load_scan(scan_dir):
    d = Path(scan_dir)
    meta = json.loads((d / "meta.json").read_text())
    frames = [json.loads(line) for line in (d / "frames.jsonl").read_text().splitlines() if line.strip()]
    return meta, frames


def resolve_angles(frames, log=print):
    """Per tilt (each tilt's calibrated pose has its own zero about the axis, since the arm's swing plane
    need not pass exactly through the axis): the tag angle where tags were seen, else the servo angle
    plus that tilt's tag - servo offset (or the overall offset if the tilt saw no tags)."""
    off_all, _ = angle_residuals([f["tag_deg"] for f in frames], [f["servo_deg"] for f in frames])
    if off_all is None:
        log("warning: no rim tags seen in any frame; using servo angles only (the object frame is arbitrary)")
        return [f["servo_deg"] for f in frames]
    offs = {}
    for t in sorted({f["tilt"] for f in frames}):
        fs = [f for f in frames if f["tilt"] == t]
        off, spread = angle_residuals([f["tag_deg"] for f in fs], [f["servo_deg"] for f in fs])
        n = sum(f["tag_deg"] is not None for f in fs)
        if off is None:
            offs[t] = off_all
            log(f"tilt {t}: no tags seen; servo angles with the overall offset {off_all:.2f} deg")
            continue
        offs[t] = off
        log(f"tilt {t}: tags seen in {n}/{len(fs)} frames; tag - servo offset {off:.2f} deg, worst disagreement {spread:.2f} deg")
        if spread > 2.0:
            log("warning: tags and servo disagree by over 2 deg: check for a slipping pinion or a bad calibration")
    return [f["tag_deg"] if f["tag_deg"] is not None else f["servo_deg"] + offs[f["tilt"]] for f in frames]


def frame_poses(meta, frames, cfg, log=print):
    calib = Calibration(cfg)
    c = meta["calib"]
    calib.poses = {float(t): np.array(T) for t, T in c["poses"].items()}
    calib.source = c["source"]
    thetas = resolve_angles(frames, log)
    return [rot_z(-th) @ calib.pose(f["tilt"]) for th, f in zip(thetas, frames)]


def mask_depth(depth_mm, K, T_O_C, cfg):
    """Zero every pixel whose point is not above the plate and inside the plate radius."""
    r = cfg["recon"]
    h, w = depth_mm.shape
    u, v = np.meshgrid(np.arange(w), np.arange(h))
    z = depth_mm
    pc = np.stack([(u - K[0, 2]) / K[0, 0] * z, (v - K[1, 2]) / K[1, 1] * z, z], -1).reshape(-1, 3)
    p = apply(T_O_C, pc).reshape(h, w, 3)
    keep = (z > 0) & (z < r["max_depth"]) & (p[..., 2] > r["min_z"]) & (np.hypot(p[..., 0], p[..., 1]) < r["plate_radius"])
    return np.where(keep, depth_mm, 0).astype(np.float32)


def reconstruct(scan_dir, cfg=None, log=print, calib=None):
    """calib: a calib.json path to use instead of the calibration saved with the scan."""
    d = Path(scan_dir)
    meta, frames = load_scan(d)
    if calib:
        meta["calib"] = json.loads(Path(calib).read_text())
        log(f"using the calibration in {calib} ({meta['calib'].get('source')}), not the one saved with the scan")
        # the tag angles saved at capture time used the old camera pose: measure them again
        from .markers import detect_rim_tags, table_angle
        cal = Calibration(cfg or meta["config"])
        cal.poses = {float(t): np.array(T) for t, T in meta["calib"]["poses"].items()}
        cal.source = meta["calib"].get("source", "file")
        Kc, dc = np.array(meta["K"]), np.array(meta["dist"])
        for f in frames:
            img = cv2.imread(str(d / f["color"]))
            if img is not None:
                tags = detect_rim_tags(img, cfg or meta["config"])
                f["tag_deg"], f["tags_used"] = table_angle(tags, Kc, dc, cal.pose(f["tilt"]), cfg or meta["config"])
    cfg = cfg or meta["config"]
    poses = frame_poses(meta, frames, cfg, log)
    mesh = largest_piece(fuse(d, meta, frames, poses, cfg))
    mesh.compute_vertex_normals()
    log(f"mesh: {len(mesh.vertices)} vertices, {len(mesh.triangles)} triangles")
    return mesh


def load_depth_mm(d, f, meta):
    return cv2.imread(str(Path(d) / f["depth"]), cv2.IMREAD_UNCHANGED).astype(np.float32) * meta["depth_units"]


def fuse(d, meta, frames, poses, cfg, depth_filter=None, voxel=None, min_weight=None):
    """TSDF-fuse the frames at the given poses (T_O_C, mm) -> legacy mesh in mm, all pieces kept.
    depth_filter(depth_mm, K, T_O_C) -> depth_mm replaces the plain plate-cylinder mask."""
    d = Path(d)
    K = np.array(meta["K"])
    r = cfg["recon"]
    voxel = voxel or r["voxel"]
    # Open3D's tensor TSDF (VoxelBlockGrid); the legacy ScalableTSDFVolume returned empty meshes on 0.20
    o3c = o3d.core
    vbg = o3d.t.geometry.VoxelBlockGrid(
        attr_names=("tsdf", "weight", "color"), attr_dtypes=(o3c.float32, o3c.float32, o3c.float32),
        attr_channels=((1), (1), (3)), voxel_size=voxel / 1000.0, block_resolution=16,
        block_count=r.get("block_count", 40000), device=o3c.Device("CPU:0"))
    Kt = o3c.Tensor(K)
    dmax = r["max_depth"] / 1000.0
    for f, T_O_C in zip(frames, poses):
        depth = load_depth_mm(d, f, meta)
        depth = depth_filter(depth, K, T_O_C) if depth_filter else mask_depth(depth, K, T_O_C, cfg)
        depth = o3d.t.geometry.Image(np.round(depth * 10).astype(np.uint16))  # 0.1 mm
        color = o3d.t.geometry.Image(np.ascontiguousarray(cv2.cvtColor(cv2.imread(str(d / f["color"])), cv2.COLOR_BGR2RGB)))
        ext = inv_T(T_O_C)
        ext[:3, 3] /= 1000.0
        Et = o3c.Tensor(ext)
        blocks = vbg.compute_unique_block_coordinates(depth, Kt, Et, 10000.0, dmax)
        vbg.integrate(blocks, depth, color, Kt, Kt, Et, 10000.0, dmax, r["trunc"] / voxel)
    mesh = vbg.extract_triangle_mesh(weight_threshold=min_weight or r.get("min_weight", 2.0)).to_legacy()
    mesh.scale(1000.0, center=(0, 0, 0))
    return mesh


def largest_piece(mesh):
    if len(mesh.triangles) == 0:
        return mesh
    clusters, counts, _ = mesh.cluster_connected_triangles()
    clusters, counts = np.asarray(clusters), np.asarray(counts)
    mesh.remove_triangles_by_mask(clusters != counts.argmax())
    mesh.remove_unreferenced_vertices()
    return mesh


def save_mesh(mesh, scan_dir, name="mesh"):
    d = Path(scan_dir)
    o3d.io.write_triangle_mesh(str(d / f"{name}.ply"), mesh)
    m = o3d.geometry.TriangleMesh(mesh)
    m.compute_triangle_normals()
    o3d.io.write_triangle_mesh(str(d / f"{name}.stl"), m)
    # a colour copy that Windows 3D Viewer, Blender and web viewers open (STL has no colour; Open3D's own
    # GLB writer produced files that don't load, so trimesh writes it)
    import trimesh
    v, f = np.asarray(mesh.vertices), np.asarray(mesh.triangles)
    rgb = np.asarray(mesh.vertex_colors) if mesh.has_vertex_colors() else None
    tm = trimesh.Trimesh(v, f, vertex_colors=None if rgb is None else np.c_[np.round(rgb * 255), np.full(len(v), 255)].astype(np.uint8), process=False)
    tm.export(str(d / f"{name}.glb"))
    return d / f"{name}.ply", d / f"{name}.stl", d / f"{name}.glb"
