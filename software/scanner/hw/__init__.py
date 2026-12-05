"""Hardware: open the real rig or a simulated one with the same parts."""
from dataclasses import dataclass

from .bus import FakeBus, FeetechBus
from .servos import TableAxis, TiltAxis


@dataclass
class Rig:
    bus: object
    table: TableAxis
    tilt: TiltAxis
    cam: object
    fake: bool
    enabled: tuple = ("table", "tilt")

    def close(self):
        """Release only the servos this rig switched on, so a table-only jog never drops an arm held by the tilt servo."""
        offs = [ax.disable for name, ax in (("table", self.table), ("tilt", self.tilt)) if name in self.enabled]
        for f in (*offs, getattr(self.cam, "close", None), self.bus.close):
            try:
                if f:
                    f()
            except Exception as e:   # keep closing the rest
                print("close:", e)


def open_bus(cfg, fake=False):
    s = cfg["servo"]
    if fake:
        return FakeBus([s["table_id"], s["tilt_id"]], {s["tilt_id"]: s["tilt_center"], s["table_id"]: 1000})
    return FeetechBus(s["port"], s["baud"])


def open_rig(cfg, fake=False, camera=True, axes=("table", "tilt")):
    s, c = cfg["servo"], cfg["camera"]
    bus = open_bus(cfg, fake)
    table = TableAxis(bus, s["table_id"], s["table_ratio"], s["table_direction"], s["table_speed"], s["table_tol"])
    tilt = TiltAxis(bus, s["tilt_id"], s["tilt_center"], s["tilt_direction"], tuple(s["tilt_limits"]), s["tilt_speed"])
    cam = None
    if camera:
        if fake:
            from .fake import FakeCamera
            cam = FakeCamera(bus, cfg)
        else:
            from .cameras import RealSenseCamera
            cam = RealSenseCamera(tuple(c["depth_size"]), tuple(c["color_size"]), c["fps"],
                                  disparity_shift=c.get("disparity_shift", 0))
    if "table" in axes:
        table.enable()
    if "tilt" in axes:
        tilt.enable()
    return Rig(bus, table, tilt, cam, fake, tuple(axes))
