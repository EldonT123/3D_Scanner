"""Post-processing: scan folder -> a clean, textured model to look at in a viewer.

`scanner finish DIR` writes, next to the scan:
    finished.glb            textured model (metres, Y up): Windows 3D Viewer, Blender, web viewers
    finished.obj/.mtl/.png  the same model in mm, Z up (for Blender, MeshLab, slicers that take OBJ)
    finished.ply            the cleaned mesh with per-point colour
    finished_preview.png    three rendered views

Steps:
1. Depth cleanup: the plate-cylinder mask, then drop pixels at depth jumps (the fuzz at silhouettes) and
   small specks (false matches from the disparity shift).
2. Ring alignment: each tilt's frames are merged into one point cloud and ICP-aligned to the rings already
   placed, starting from the ring with most points. This fixes small pose errors between rings (doubled edges).
3. TSDF fusion at the corrected poses.
4. Mesh cleanup: largest piece, the thin skirt at plate level outside the object's footprint, floaters,
   light Taubin smoothing, then decimated to a triangle budget. (Open3D's fill_holes is not used:
   on 0.20 it crashed the process with an access violation on a real scan.)
5. Texture: a UV atlas, then each texel is coloured from the photos that see it most squarely (see
   texture()). Open3D's project_images_to_albedo is not used: on 0.20 it looped forever on real scans and
   averages every view equally, which blurs. Each frame's brightness is first matched to the fused colours
   (the camera's auto-exposure changes between frames). Texels no photo sees keep the fused per-point colour;
   charts are padded so seams don't bleed.
"""
import json
import math
from pathlib import Path

import cv2
import numpy as np
import open3d as o3d

from .geometry import apply, inv_T
from .recon import frame_poses, fuse, largest_piece, load_depth_mm, load_scan, mask_depth

DEFAULTS = {"edge_mm": 3.0, "edge_frac": 0.02, "min_blob_px": 400, "ring_step": 2,
            "icp_scales": [4.0, 2.0, 1.0], "icp_max_shift": 5.0, "icp_max_turn": 3.0,
            "skirt_z": 5.0, "skirt_ref": [6.0, 14.0], "skirt_grow": 1.0, "cap": True, "smooth_iters": 5,
            "triangles": 100000, "tex_size": 2048, "max_images": 216, "sharp_keep": 0.7,
            "cos_min": 0.2, "cos_power": 6}


# ---------------------------------------------------------------- 1. depth cleanup
def clean_depth(z, K, T_O_C, cfg, o):
    z = mask_depth(z, K, T_O_C, cfg)
    k = np.ones((3, 3), np.uint8)
    jump = cv2.dilate(z, k) - cv2.erode(z, k)        # a zero neighbour counts as a jump: trims every edge by 1 px
    z = np.where(jump > np.maximum(o["edge_mm"], o["edge_frac"] * z), 0, z)
    valid = (z > 0).astype(np.uint8)
    n, lab, stats, _ = cv2.connectedComponentsWithStats(valid, connectivity=8)
    small = np.where(stats[:, cv2.CC_STAT_AREA] < o["min_blob_px"])[0]
    z[np.isin(lab, small[small > 0])] = 0
    return z.astype(np.float32)


def backproject(z, K, T_O_C, step=3):
    zs = z[::step, ::step]
    v, u = np.nonzero(zs > 0)
    zz = zs[v, u]
    u, v = u * step, v * step
    pc = np.c_[(u - K[0, 2]) / K[0, 0] * zz, (v - K[1, 2]) / K[1, 1] * zz, zz]
    return apply(T_O_C, pc)


# ---------------------------------------------------------------- 2. ring alignment
def ring_clouds(d, meta, frames, poses, cfg, o):
    K = np.array(meta["K"])
    rings = {}
    for idx, (f, T) in enumerate(zip(frames, poses)):
        rings.setdefault(f["tilt"], []).append(idx)
    clouds = {}
    for t, idxs in rings.items():
        pts = [backproject(clean_depth(load_depth_mm(d, frames[i], meta), K, poses[i], cfg, o), K, poses[i])
               for i in idxs[::o["ring_step"]]]
        pc = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(np.concatenate(pts)))
        pc = pc.voxel_down_sample(1.0)
        pc.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=3.0, max_nn=30))
        clouds[t] = pc
    return rings, clouds


def align_rings(clouds, o, log):
    """{tilt: 4x4 correction} in the object frame (corrected point = C @ point)."""
    reg = o3d.pipelines.registration
    order = sorted(clouds, key=lambda t: -len(clouds[t].points))
    ref = order[0]
    order = [ref] + sorted(order[1:], key=lambda t: abs(t - ref))
    corr = {ref: np.eye(4)}
    merged = o3d.geometry.PointCloud(clouds[ref])
    log(f"ring alignment: reference ring {ref} deg ({len(clouds[ref].points)} points)")
    for t in order[1:]:
        src, C = clouds[t], np.eye(4)
        before = reg.evaluate_registration(src, merged, 1.0, C)
        for dist in o["icp_scales"]:
            est = reg.TransformationEstimationPointToPlane(reg.TukeyLoss(k=dist / 2))
            C = reg.registration_icp(src, merged, dist, C, est,
                                     reg.ICPConvergenceCriteria(max_iteration=60)).transformation
        after = reg.evaluate_registration(src, merged, 1.0, C)
        shift = float(np.linalg.norm(C[:3, 3]))
        turn = math.degrees(math.acos(np.clip((np.trace(C[:3, :3]) - 1) / 2, -1, 1)))
        ok = (shift <= o["icp_max_shift"] and turn <= o["icp_max_turn"]
              and after.inlier_rmse <= before.inlier_rmse and after.fitness >= before.fitness - 0.02)
        log(f"  ring {t:5.1f}: moved {shift:.2f} mm, {turn:.2f} deg; overlap within 1 mm "
            f"{before.fitness * 100:.0f} % -> {after.fitness * 100:.0f} %, rms {before.inlier_rmse:.2f} -> "
            f"{after.inlier_rmse:.2f} mm" + ("" if ok else "  (rejected, left as it was)"))
        corr[t] = C if ok else np.eye(4)
        merged += o3d.geometry.PointCloud(src).transform(corr[t])
        merged = merged.voxel_down_sample(1.0)
        merged.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=3.0, max_nn=30))
    return corr


# ---------------------------------------------------------------- 4. mesh cleanup
def remove_small_pieces(mesh, frac=0.02):
    clusters, counts, _ = mesh.cluster_connected_triangles()
    clusters, counts = np.asarray(clusters), np.asarray(counts)
    mesh.remove_triangles_by_mask(counts[clusters] < frac * counts.max())
    mesh.remove_unreferenced_vertices()
    return mesh


def remove_skirt(mesh, o):
    """Drop triangles low on the plate that lie outside the object's footprint (taken a little higher up)."""
    v, tri = np.asarray(mesh.vertices), np.asarray(mesh.triangles)
    lo, hi = o["skirt_ref"]
    ref = v[(v[:, 2] > lo) & (v[:, 2] < hi), :2]
    if len(ref) < 50:
        return mesh
    res = 0.5
    org = ref.min(0) - 20
    size = np.ceil((ref.max(0) + 20 - org) / res).astype(int)
    img = np.zeros((size[1], size[0]), np.uint8)
    px = ((ref - org) / res).astype(int)
    img[px[:, 1], px[:, 0]] = 255
    img = cv2.morphologyEx(img, cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8))
    cnts, _ = cv2.findContours(img, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    img = cv2.drawContours(np.zeros_like(img), cnts, -1, 255, cv2.FILLED)   # fill the inside (a mug is hollow)
    g = int(round(o["skirt_grow"] / res))
    img = cv2.dilate(img, np.ones((2 * g + 1, 2 * g + 1), np.uint8))
    c = v[tri].mean(1)
    q = np.floor((c[:, :2] - org) / res).astype(int)
    inside = np.zeros(len(tri), bool)
    ok = (q[:, 0] >= 0) & (q[:, 1] >= 0) & (q[:, 0] < size[0]) & (q[:, 1] < size[1])
    inside[ok] = img[q[ok, 1], q[ok, 0]] > 0
    mesh.remove_triangles_by_mask((c[:, 2] < o["skirt_z"]) & ~inside)
    mesh.remove_unreferenced_vertices()
    return mesh


def cap_bottom(mesh, o, log):
    """Close the open bottom (the cameras never see the underside) with a flat fan at the lowest point,
    coloured from its rim, so the model is a closed object."""
    tri = np.asarray(mesh.triangles)
    v = np.asarray(mesh.vertices)
    directed = np.r_[tri[:, [0, 1]], tri[:, [1, 2]], tri[:, [2, 0]]]
    und = np.sort(directed, axis=1)
    _, inv, cnt = np.unique(und, axis=0, return_inverse=True, return_counts=True)
    bnd = directed[cnt[inv.reshape(-1)] == 1]
    out = {}
    for a, b in bnd:
        out.setdefault(int(a), []).append(int(b))
    loops = []
    # walk edges, not vertices: a ragged rim has a few vertices where two boundary runs touch
    for start in list(out):
        while out.get(start):
            loop, cur = [start], out[start].pop()
            while cur != start and out.get(cur) and len(loop) < len(bnd):
                loop.append(cur)
                cur = out[cur].pop()
            if cur == start and len(loop) > 20:
                loops.append(loop)
    low = [lp for lp in loops if v[lp, 2].mean() < o["skirt_ref"][0]]
    if not low:
        log("  bottom: no open rim found to cap")
        return mesh
    loop = max(low, key=len)
    ctr = v[loop].mean(0)
    ctr[2] = v[loop, 2].min()
    ci = len(v)
    new_tri = [[loop[(k + 1) % len(loop)], loop[k], ci] for k in range(len(loop))]   # opposite winding to the rim
    col = np.asarray(mesh.vertex_colors).copy() if mesh.has_vertex_colors() else None   # read before resizing
    mesh.vertices = o3d.utility.Vector3dVector(np.r_[v, ctr[None]])
    if col is not None:
        mesh.vertex_colors = o3d.utility.Vector3dVector(np.r_[col, col[loop].mean(0)[None]])
    mesh.triangles = o3d.utility.Vector3iVector(np.r_[tri, new_tri])
    log(f"  bottom capped ({len(loop)}-edge rim at z {ctr[2]:.1f} mm)")
    return mesh


def make_manifold(mesh, rounds=5):
    """Remove non-manifold edges and vertices (UVAtlas refuses them), repeating as removal can expose more."""
    for _ in range(rounds):
        mesh.remove_non_manifold_edges()
        bad = np.asarray(mesh.get_non_manifold_vertices())
        if not len(bad) and mesh.is_edge_manifold(allow_boundary_edges=True):
            break
        if len(bad):
            mesh.remove_vertices_by_index(bad.tolist())
        mesh.remove_degenerate_triangles()
        mesh.remove_unreferenced_vertices()
    return mesh


def transfer_colours(dst, src):
    tree = o3d.geometry.KDTreeFlann(src)
    sc = np.asarray(src.vertex_colors)
    dst.vertex_colors = o3d.utility.Vector3dVector(
        np.array([sc[tree.search_knn_vector_3d(p, 1)[1][0]] for p in np.asarray(dst.vertices)]))
    return dst


def clean_mesh(mesh, o, log):
    n0 = len(mesh.triangles)
    mesh = largest_piece(mesh)
    mesh = remove_skirt(mesh, o)
    mesh = remove_small_pieces(mesh)
    mesh.remove_degenerate_triangles()
    mesh.remove_duplicated_triangles()
    mesh.remove_non_manifold_edges()
    if o["cap"]:
        mesh = cap_bottom(mesh, o, log)
    coloured = o3d.geometry.TriangleMesh(mesh)
    if o["smooth_iters"]:
        mesh = mesh.filter_smooth_taubin(number_of_iterations=o["smooth_iters"])
    if len(mesh.triangles) > o["triangles"]:
        mesh = mesh.simplify_quadric_decimation(o["triangles"])
    mesh = transfer_colours(mesh, coloured)   # smoothing and decimation can lose or blur colours
    mesh = make_manifold(mesh)
    mesh.compute_vertex_normals()
    log(f"mesh cleanup: {n0} -> {len(mesh.triangles)} triangles")
    return mesh


# ---------------------------------------------------------------- 5. texture
def sharpness(img):
    g = cv2.cvtColor(cv2.resize(img, None, fx=0.5, fy=0.5), cv2.COLOR_BGR2GRAY)
    return cv2.Laplacian(g, cv2.CV_64F).var()


def pick_frames(d, frames, o):
    sharp = np.array([sharpness(cv2.imread(str(Path(d) / f["color"]))) for f in frames])
    keep = []
    for t in sorted({f["tilt"] for f in frames}):
        idx = [i for i, f in enumerate(frames) if f["tilt"] == t]
        med = np.median(sharp[idx])
        keep += [i for i in idx if sharp[i] >= o["sharp_keep"] * med]
    if len(keep) > o["max_images"]:
        keep = [keep[int(j)] for j in np.linspace(0, len(keep) - 1, o["max_images"])]
    return keep


def exposure_gains(img_rgb, K, T_O_C, mesh, scene, sample):
    """Per-channel gains that bring this frame's colours to the fused colours, from visible vertices."""
    v = np.asarray(mesh.vertices)[sample]
    n = np.asarray(mesh.vertex_normals)[sample]
    ref = np.asarray(mesh.vertex_colors)[sample] * 255
    c = T_O_C[:3, 3]
    to_cam = c - v
    dist = np.linalg.norm(to_cam, axis=1)
    facing = (n * to_cam).sum(1) > 0.4 * dist
    pc = apply(inv_T(T_O_C), v)
    u = K[0, 0] * pc[:, 0] / pc[:, 2] + K[0, 2]
    w = K[1, 1] * pc[:, 1] / pc[:, 2] + K[1, 2]
    h, wd = img_rgb.shape[:2]
    inimg = facing & (pc[:, 2] > 0) & (u >= 0) & (u < wd - 1) & (w >= 0) & (w < h - 1)
    if inimg.sum() < 100:
        return np.ones(3)
    dirs = -to_cam[inimg] / dist[inimg, None]
    rays = np.c_[np.repeat(c[None], inimg.sum(), 0), dirs].astype(np.float32)
    hit = scene.cast_rays(o3d.core.Tensor(rays))["t_hit"].numpy()
    vis = np.abs(hit - dist[inimg]) < 1.5
    if vis.sum() < 100:
        return np.ones(3)
    pix = img_rgb[np.round(w[inimg][vis]).astype(int), np.round(u[inimg][vis]).astype(int)].astype(float)
    r = ref[inimg][vis]
    good = (pix.max(1) < 250) & (pix.min(1) > 8)
    if good.sum() < 50:
        return np.ones(3)
    return np.clip(r[good].sum(0) / pix[good].sum(0), 0.6, 1.6)


def pad_charts(tex, filled, iters=16):
    """Grow chart colours outward into the gutters so seams and mipmaps don't pull in black."""
    tex, filled = tex.copy(), filled.copy()
    k = np.ones((3, 3), np.uint8)
    for _ in range(iters):
        grown = cv2.dilate(tex, k)
        ring = (cv2.dilate(filled.astype(np.uint8), k) > 0) & ~filled
        if not ring.any():
            break
        tex[ring] = grown[ring]
        filled |= ring
    return tex


def bake_texels(mesh, uv, size):
    """Per texel of the atlas: chart mask, surface point, normal and fused colour.

    Rasterised here (each triangle filled into a triangle-id image, then barycentric interpolation), because
    Open3D 0.20's bake_vertex_attr_textures and project_images_to_albedo both looped forever on
    "Cannot get length of a 0-dimensional shape" with these meshes. Texel row = v * size, column = u * size.
    """
    tri = np.asarray(mesh.triangles)
    V, Nv, Cv = np.asarray(mesh.vertices), np.asarray(mesh.vertex_normals), np.asarray(mesh.vertex_colors)
    px = uv.reshape(-1, 3, 2) * size
    tid = np.full((size, size), -1, np.int32)
    pts = np.round(px * 16).astype(np.int32)                    # 4 bits of sub-pixel precision
    for t in range(len(tri)):
        cv2.fillConvexPoly(tid, pts[t], int(t), lineType=cv2.LINE_8, shift=4)
    mask = tid >= 0
    ys, xs = np.nonzero(mask)
    t = tid[ys, xs]
    q = np.c_[xs + 0.5, ys + 0.5]
    a_, b_, c_ = px[t, 0], px[t, 1], px[t, 2]
    v0, v1, v2 = b_ - a_, c_ - a_, q - a_
    d00, d01, d11 = (v0 * v0).sum(1), (v0 * v1).sum(1), (v1 * v1).sum(1)
    d20, d21 = (v2 * v0).sum(1), (v2 * v1).sum(1)
    den = np.where(np.abs(d00 * d11 - d01 * d01) < 1e-12, 1e-12, d00 * d11 - d01 * d01)
    wb = (d11 * d20 - d01 * d21) / den
    wc = (d00 * d21 - d01 * d20) / den
    w = np.clip(np.c_[1 - wb - wc, wb, wc], 0, 1)               # texels just outside an edge: clamp onto it
    w /= w.sum(1, keepdims=True)
    corners = tri[t]
    interp = lambda A: (A[corners] * w[:, :, None]).sum(1)
    nrm = interp(Nv)
    nrm /= np.maximum(np.linalg.norm(nrm, axis=1, keepdims=True), 1e-9)
    return mask, interp(V), nrm, interp(Cv)


def bilinear(img, u, v):
    """Colours at sub-pixel positions (cv2.remap caps the sample count at 32767)."""
    x0, y0 = np.floor(u).astype(int), np.floor(v).astype(int)
    fx, fy = (u - x0)[:, None], (v - y0)[:, None]
    im = img.astype(np.float64)
    return ((im[y0, x0] * (1 - fx) + im[y0, x0 + 1] * fx) * (1 - fy)
            + (im[y0 + 1, x0] * (1 - fx) + im[y0 + 1, x0 + 1] * fx) * fy)


def depth_view(scene, K, T_O_C, size, scale=0.5):
    """The mesh's own depth map from a camera (at reduced resolution) and a mask of its silhouette edges."""
    w, h = int(size[0] * scale), int(size[1] * scale)
    Ks = K.copy()
    Ks[:2] *= scale
    rays = scene.create_rays_pinhole(o3d.core.Tensor(Ks), o3d.core.Tensor(inv_T(T_O_C)), w, h)
    t = scene.cast_rays(rays)["t_hit"].numpy()
    z = t * (rays.numpy()[..., 3:] @ T_O_C[:3, 2])
    z = np.where(np.isfinite(z), z, 1e5).astype(np.float32)
    k = np.ones((3, 3), np.uint8)
    edge = (cv2.dilate(z, k) - cv2.erode(z, k)) > 4.0          # depth jumps, incl. the object's outline
    edge = cv2.dilate(edge.astype(np.uint8), k) > 0
    return z, edge


def texture(d, meta, frames, poses, mesh, o, log):
    """Colour every texel from the photos that see it best.

    For each texel: its surface point and normal are baked from the mesh. For each photo: the texels that face
    the camera, lie inside the image and aren't hidden (checked against the mesh's depth map from that camera)
    get a sample, weighted by cos(view angle)^p x relative sharpness^2 x distance from the image border. A high
    p makes the straight-on views dominate, so slightly mis-registered side views don't blur the colour.
    Texels near a depth jump in a view (the outline) are skipped in that view, so the background can't bleed in.
    A second pass down-weights samples much brighter than the first-pass colour: specular highlights on gloss.
    Each photo's colours are first scaled to match the fused colours (auto-exposure varies between frames).
    """
    K = np.array(meta["K"])
    W, H = meta["size"]
    S = o["tex_size"]
    tm = o3d.t.geometry.TriangleMesh.from_legacy(mesh)
    log(f"UV atlas for {len(mesh.triangles)} triangles ({S} px texture)...")
    tm.compute_uvatlas(size=S, gutter=4.0, parallel_partitions=4)
    uv = tm.triangle["texture_uvs"].numpy().reshape(-1, 2)   # per triangle corner
    mask, P, N, fused = bake_texels(mesh, uv, S)
    log(f"  {len(P)} texels on the surface")
    keep = pick_frames(d, frames, o)
    sharp = {i: sharpness(cv2.imread(str(Path(d) / frames[i]["color"]))) for i in keep}
    med = {t: np.median([sharp[i] for i in keep if frames[i]["tilt"] == t]) for t in {frames[i]["tilt"] for i in keep}}
    scene = o3d.t.geometry.RaycastingScene()
    scene.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(mesh))
    sample = np.random.default_rng(0).choice(len(mesh.vertices), min(6000, len(mesh.vertices)), replace=False)
    log(f"colouring from {len(keep)} of {len(frames)} photos (motion-blurred ones dropped), two passes...")
    views, gains = {}, []
    first = None
    for pas in (1, 2):
        acc_c = np.zeros((len(P), 3))
        acc_w = np.zeros(len(P))
        for n_done, i in enumerate(keep):
            T = poses[i]
            img = cv2.cvtColor(cv2.imread(str(Path(d) / frames[i]["color"])), cv2.COLOR_BGR2RGB)
            if pas == 1:
                g = exposure_gains(img, K, T, mesh, scene, sample)
                views[i] = (*depth_view(scene, K, T, (W, H)), g)
                gains.append(g)
            zb, edge, g = views[i]
            c = T[:3, 3]
            pc = (P - c) @ T[:3, :3]                        # camera coordinates
            z = pc[:, 2]
            to_cam = c - P
            dist = np.linalg.norm(to_cam, axis=1)
            cos = (N * to_cam).sum(1) / dist
            with np.errstate(divide="ignore", invalid="ignore"):
                u = K[0, 0] * pc[:, 0] / z + K[0, 2]
                v = K[1, 1] * pc[:, 1] / z + K[1, 2]
            cand = np.nonzero((z > 0) & (cos > o["cos_min"]) & (u >= 1) & (u < W - 2) & (v >= 1) & (v < H - 2))[0]
            ui = np.clip((u[cand] * 0.5).astype(int), 0, zb.shape[1] - 1)
            vi = np.clip((v[cand] * 0.5).astype(int), 0, zb.shape[0] - 1)
            vis = (zb[vi, ui] >= z[cand] - (1.0 + 0.005 * z[cand])) & ~edge[vi, ui]
            sel = cand[vis]
            if not len(sel):
                continue
            col = bilinear(img, u[sel], v[sel]) * g
            border = np.clip(np.minimum.reduce([u[sel], v[sel], W - u[sel], H - v[sel]]) / 40.0, 0.05, 1.0)
            wgt = cos[sel] ** o["cos_power"] * (sharp[i] / med[frames[i]["tilt"]]) ** 2 * border
            if pas == 2:   # specular highlights: samples well above the first-pass colour count for little
                lum = col @ [0.3, 0.59, 0.11]
                ref = first[sel] @ [0.3, 0.59, 0.11]
                wgt *= np.exp(-np.clip(lum - ref - 15.0, 0, None) / 12.0)
            acc_c[sel] += wgt[:, None] * col
            acc_w[sel] += wgt
            if (n_done + 1) % 50 == 0:
                log(f"  pass {pas}: {n_done + 1}/{len(keep)} photos")
        first = np.where(acc_w[:, None] > 0, acc_c / np.maximum(acc_w, 1e-12)[:, None], fused[:, :3] * 255)
        if pas == 1:
            gains = np.array(gains)
            log(f"  exposure gains {gains.min():.2f} .. {gains.max():.2f} (median {np.median(gains):.2f})")
    seen = acc_w > 0
    log(f"  photos cover {100 * seen.mean():.1f} % of the surface; the rest uses the fused colours")
    tex = np.zeros((S, S, 3), np.uint8)
    tex[mask] = np.clip(np.round(first), 0, 255).astype(np.uint8)
    tex = pad_charts(tex, mask.copy())
    return tex, uv


def uv_flip(tex, uv, mesh):
    """Open3D's and glTF's v axes may differ: pick the one where the texture matches the per-point colours."""
    tri = np.asarray(mesh.triangles).reshape(-1)
    ref = np.asarray(mesh.vertex_colors)[tri] * 255
    h, w = tex.shape[:2]
    errs = []
    for flip in (False, True):
        vv = 1 - uv[:, 1] if flip else uv[:, 1]
        x = np.clip((uv[:, 0] * w).astype(int), 0, w - 1)
        y = np.clip((vv * h).astype(int), 0, h - 1)
        errs.append(np.median(np.abs(tex[y, x].astype(float) - ref).sum(1)))
    return errs[1] < errs[0], errs


# ---------------------------------------------------------------- export
def export(mesh, tex, uv, out, name, log):
    import trimesh
    from PIL import Image
    tri = np.asarray(mesh.triangles)
    v, nrm = np.asarray(mesh.vertices), np.asarray(mesh.vertex_normals)
    flip, errs = uv_flip(tex, uv, mesh)
    log(f"  uv orientation check: colour error {errs[0]:.0f} as is, {errs[1]:.0f} flipped -> "
        f"{'flipped' if flip else 'as is'}")
    uvs = uv.copy()
    if not flip:   # trimesh/glTF want v up from the bottom of the image; Open3D's sampled top-down
        uvs[:, 1] = 1 - uvs[:, 1]
    # split vertices only where the UV differs (chart seams)
    corner_v = tri.reshape(-1)
    key = np.c_[corner_v, np.round(uvs * 1e6)].astype(np.int64)
    _, first, inv = np.unique(key, axis=0, return_index=True, return_inverse=True)
    inv = inv.reshape(-1)
    nv, nuv, nn = v[corner_v[first]], uvs[first], nrm[corner_v[first]]
    faces = inv.reshape(-1, 3)
    img = Image.fromarray(tex)
    mat = trimesh.visual.material.PBRMaterial(baseColorTexture=img, metallicFactor=0.0, roughnessFactor=0.75,
                                              name=name)
    tm = trimesh.Trimesh(nv, faces, vertex_normals=nn, process=False,
                         visual=trimesh.visual.TextureVisuals(uv=nuv, material=mat))
    # OBJ: mm, Z up, as scanned
    tm.export(str(out / f"{name}.obj"))
    # GLB: metres, Y up (glTF convention), so it stands upright in viewers
    g = tm.copy()
    g.apply_transform(np.array([[1, 0, 0, 0], [0, 0, 1, 0], [0, -1, 0, 0], [0, 0, 0, 1]], float))
    g.apply_scale(0.001)
    g.export(str(out / f"{name}.glb"))
    o3d.io.write_triangle_mesh(str(out / f"{name}.ply"), mesh)
    cv2.imwrite(str(out / f"{name}_texture.png"), cv2.cvtColor(tex, cv2.COLOR_RGB2BGR))


def preview(out, name, log):
    """Render the exported GLB (so the check is of the file a viewer opens) from three sides, unlit, so the
    texture shows as it is. Open3D's offscreen renderer outputs linear values without the sRGB encoding a
    screen needs (checked 2026-12-04: its render matched the photo converted to linear), so encode here."""
    try:
        m = o3d.io.read_triangle_model(str(out / f"{name}.glb"))
        for mat in m.materials:
            mat.shader = "defaultUnlit"
        r = o3d.visualization.rendering.OffscreenRenderer(560, 560)
        r.scene.set_background([1, 1, 1, 1])   # white stays white through the encoding below
        r.scene.add_model("m", m)
        views = []
        for eye in ([0.26, 0.16, 0.2], [-0.25, 0.14, -0.22], [0.03, 0.33, 0.04]):   # metres, Y up
            r.setup_camera(38, [0, 0.05, 0], eye, [0, 1, 0])
            img = np.asarray(r.render_to_image()).astype(np.float64) / 255
            srgb = np.where(img <= 0.0031308, 12.92 * img, 1.055 * img ** (1 / 2.4) - 0.055)
            views.append(np.clip(srgb * 255, 0, 255).astype(np.uint8)[:, :, ::-1])
        cv2.imwrite(str(out / f"{name}_preview.png"), np.hstack(views))
    except Exception as e:   # no GPU / renderer: not essential
        log("  preview skipped:", e)


# ---------------------------------------------------------------- pipeline
def finish(scan_dir, cfg=None, log=print, align=True, **over):
    d = Path(scan_dir)
    meta, frames = load_scan(d)
    cfg = cfg or meta["config"]
    o = {**DEFAULTS, **cfg.get("finish", {}), **{k: v for k, v in over.items() if v is not None}}
    poses = frame_poses(meta, frames, cfg, log)
    if align:
        rings, clouds = ring_clouds(d, meta, frames, poses, cfg, o)
        corr = align_rings(clouds, o, log)
        poses = [corr[f["tilt"]] @ T for f, T in zip(frames, poses)]
        (d / "finished_poses.json").write_text(json.dumps({str(t): C.tolist() for t, C in corr.items()}))
    log("fusing the cleaned depth at the corrected poses...")
    raw = fuse(d, meta, frames, poses, cfg, depth_filter=lambda z, K_, T: clean_depth(z, K_, T, cfg, o))
    mesh = clean_mesh(o3d.geometry.TriangleMesh(raw), o, log)
    try:
        tex, uv = texture(d, meta, frames, poses, mesh, o, log)
    except RuntimeError as e:   # UVAtlas refuses some meshes ("Non-manifold mesh"): retry without the cap
        if "manifold" not in str(e) or not o["cap"]:
            raise
        log("  the UV unwrapper refused the capped mesh; redoing the cleanup without the bottom cap")
        mesh = clean_mesh(raw, {**o, "cap": False}, log)
        tex, uv = texture(d, meta, frames, poses, mesh, o, log)
    name = "finished"
    export(mesh, tex, uv, d, name, log)
    preview(d, name, log)
    return [d / f"{name}.{e}" for e in ("glb", "obj", "ply")] + [d / f"{name}_preview.png"]
