"""Simulated D436: ray-casts a test object on the turntable from the pose the fake servos are in, and
paints the rim tags into the colour image so the ArUco code runs on it. Lets the whole pipeline run
(and be tested) before any hardware is connected."""
import cv2
import numpy as np
import open3d as o3d

from ..geometry import apply, inv_T, nominal_cam_pose, rim_tags, rot_z
from .bus import TICKS
from .cameras import Frame


def annulus(r0, r1, z0, z1, n=128):
    a = np.linspace(0, 2 * np.pi, n, endpoint=False)
    ring = lambda r, z: np.stack([r * np.cos(a), r * np.sin(a), np.full(n, z)], 1)
    v = np.concatenate([ring(r0, z0), ring(r1, z0), ring(r0, z1), ring(r1, z1)])
    tris = []
    for i in range(n):
        j = (i + 1) % n
        for p, q in ((0, 1), (2, 3), (0, 2), (1, 3)):   # bottom, top, inner wall, outer wall
            tris += [[p * n + i, q * n + i, q * n + j], [p * n + i, q * n + j, p * n + j]]
    m = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(v), o3d.utility.Vector3iVector(np.array(tris)))
    return m


def test_object():
    """A cylinder with a block on its side and a ball on top, standing on the plate (object frame, mm)."""
    body = o3d.geometry.TriangleMesh.create_cylinder(radius=30, height=70, resolution=96)
    body.translate((0, 0, 35 - 0.8))
    block = o3d.geometry.TriangleMesh.create_box(14, 20, 40)
    block.translate((28, -10, 10))
    ball = o3d.geometry.TriangleMesh.create_sphere(radius=18, resolution=48)
    ball.translate((5, 8, 69.2 + 12))
    return body + block + ball


def turntable_meshes():
    plate = o3d.geometry.TriangleMesh.create_cylinder(radius=88.9, height=3.2, resolution=128)
    plate.translate((0, 0, -0.8 - 1.6))
    return plate + annulus(92.0, 105.0, -12.0, 0.0)


class FakeCamera:
    name = "simulated D436"

    def __init__(self, bus, cfg, table_offset_deg=12.0, noise_mm=0.4, seed=0):
        self.bus, self.cfg, self.offset, self.noise = bus, cfg, table_offset_deg, noise_mm
        self.rng = np.random.default_rng(seed)
        w, h = cfg["camera"]["color_size"]
        f = 920.0 * w / 1280.0
        self.K = np.array([[f, 0, w / 2], [0, f, h / 2], [0, 0, 1.0]])
        self.dist = np.zeros(5)
        self.size = (w, h)
        self.depth_units = 0.1
        s = cfg["servo"]
        self.table_start = bus.true_ticks(s["table_id"])
        self.scene = o3d.t.geometry.RaycastingScene()
        self.obj_id = self.scene.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(test_object()))
        self.scene.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(turntable_meshes()))
        d = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, cfg["aruco"]["dictionary"]))
        self.tags = {i: (c, cv2.aruco.generateImageMarker(d, i, 60)) for i, (_, _, c) in rim_tags(cfg).items()}

    def truth(self):
        """(table angle of the object frame, tilt) that the fake servos are actually at."""
        s = self.cfg["servo"]
        dt = self.bus.true_ticks(s["table_id"]) - self.table_start
        theta = self.offset + s["table_direction"] * dt * 360.0 / (TICKS * s["table_ratio"])
        tilt = s["tilt_direction"] * (self.bus.true_ticks(s["tilt_id"]) - s["tilt_center"]) * 360.0 / TICKS
        return theta, tilt

    def true_pose(self):
        """T_O_C the frame was rendered from."""
        theta, tilt = self.truth()
        return rot_z(-theta) @ nominal_cam_pose(tilt, self.cfg)

    def skip(self):
        self.bus.sleep(1 / 30)   # one frame interval on the virtual clock

    def grab(self, n=1):
        self.bus.sleep(1 / 30)   # a frame takes a frame interval to arrive; matters when the table is spinning
        w, h = self.size
        T_O_C = self.true_pose()
        T_C_O = inv_T(T_O_C)
        rays = o3d.t.geometry.RaycastingScene.create_rays_pinhole(
            o3d.core.Tensor(self.K), o3d.core.Tensor(T_C_O), w, h)
        ans = self.scene.cast_rays(rays)
        t = ans["t_hit"].numpy()
        hit = np.isfinite(t)
        z = np.where(hit, t * (rays.numpy()[..., 3:] @ T_O_C[:3, 2]), 0.0)
        z = np.where(hit, z + self.rng.normal(0, self.noise, z.shape), 0.0)
        depth = np.clip(np.round(z / self.depth_units), 0, 65535).astype(np.uint16)

        gid = ans["geometry_ids"].numpy()
        color = np.full((h, w), 215, np.uint8)
        color[hit & (gid == self.obj_id)] = 120
        for corners, img in self.tags.values():
            pc = apply(T_C_O, corners)
            if (pc[:, 2] <= 1).any():
                continue
            px = (pc[:, :2] / pc[:, 2:]) @ self.K[:2, :2].T + self.K[:2, 2]
            cx, cy = px.mean(0).astype(int)
            if not (0 <= cx < w and 0 <= cy < h) or (depth[cy, cx] and z[cy, cx] < pc[:, 2].mean() - 3):
                continue   # off screen or hidden behind the object
            s = img.shape[0]
            M = cv2.getPerspectiveTransform(np.float32([[0, 0], [s, 0], [s, s], [0, s]]), px.astype(np.float32))
            warped = cv2.warpPerspective(img, M, (w, h), flags=cv2.INTER_LINEAR, borderValue=0)
            mask = cv2.warpPerspective(np.full_like(img, 255), M, (w, h), flags=cv2.INTER_LINEAR, borderValue=0)
            sel = mask > 128
            color[sel] = warped[sel]
        return Frame(depth, cv2.cvtColor(color, cv2.COLOR_GRAY2BGR))

    def close(self):
        pass


def ground_truth_error(mesh_mm):
    """Mean and 95th-percentile distance (mm) from the reconstructed vertices to the true test object."""
    sc = o3d.t.geometry.RaycastingScene()
    sc.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(test_object()))
    v = np.asarray(mesh_mm.vertices, dtype=np.float32)
    d = sc.compute_distance(o3d.core.Tensor(v)).numpy()
    return float(d.mean()), float(np.percentile(d, 95))
