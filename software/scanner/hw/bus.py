"""Feetech STS3215 bus: the real one (feetech-servo-sdk) and a simulated one with the same interface.

Interface: ping(id) -> model | None, read(id, name) -> int, write(id, name, value), sleep(s), now(), close().
Register addresses are the STS3215 control table as used by lerobot's FeetechMotorsBus.
"""
import time

# name: (address, bytes)
REG = {
    "Operating_Mode": (33, 1),      # 0 = position, 1 = velocity (EEPROM: unlock first)
    "Torque_Enable": (40, 1),
    "Acceleration": (41, 1),
    "Goal_Position": (42, 2),
    "Goal_Velocity": (46, 2),       # velocity mode: target speed; position mode: speed limit (0 = max)
    "Lock": (55, 1),                # 0 = EEPROM writable
    "Present_Position": (56, 2),    # 0..4095, one turn
    "Present_Velocity": (58, 2),
    "Present_Load": (60, 2),        # 0..1000 = 0..100 % of max torque, sign in bit 10
    "Present_Voltage": (62, 1),     # 0.1 V
    "Present_Temperature": (63, 1), # deg C
    "Moving": (66, 1),
}
SIGN_BIT = {"Goal_Velocity": 15, "Present_Velocity": 15, "Present_Load": 10}   # sign-magnitude encoding
TICKS = 4096


def _encode(name, v):
    b = SIGN_BIT.get(name)
    if b is None or v >= 0:
        return int(v)
    return (int(-v) & ((1 << b) - 1)) | (1 << b)


def _decode(name, raw):
    b = SIGN_BIT.get(name)
    if b is not None and raw & (1 << b):
        return -(raw & ((1 << b) - 1))
    return raw


class FeetechBus:
    def __init__(self, port, baud=1_000_000, retries=3):
        import scservo_sdk as scs   # pip package: feetech-servo-sdk (install with `uv sync --extra hw`)
        self.scs, self.retries = scs, retries
        self.port = scs.PortHandler(port)
        if not self.port.openPort():
            raise IOError(f"cannot open servo port {port}")
        if not self.port.setBaudRate(baud):
            raise IOError(f"cannot set baud rate {baud} on {port}")
        self.pkt = scs.PacketHandler(0)   # protocol 0 = STS / SMS series

    def ping(self, sid):
        model, comm, _ = self.pkt.ping(self.port, sid)
        return model if comm == self.scs.COMM_SUCCESS else None

    def _txrx(self, fn, *args):
        for attempt in range(self.retries):
            res = fn(self.port, *args)
            comm = res[-2]
            if comm == self.scs.COMM_SUCCESS:
                return res
        raise IOError(f"servo bus: {self.pkt.getTxRxResult(comm)} (id {args[0]}, addr {args[1]})")

    def read(self, sid, name):
        addr, n = REG[name]
        fn = self.pkt.read1ByteTxRx if n == 1 else self.pkt.read2ByteTxRx
        raw, _, _ = self._txrx(fn, sid, addr)
        return _decode(name, raw)

    def write(self, sid, name, value):
        addr, n = REG[name]
        fn = self.pkt.write1ByteTxRx if n == 1 else self.pkt.write2ByteTxRx
        self._txrx(fn, sid, addr, _encode(name, value))

    def sleep(self, s):
        time.sleep(s)

    def now(self):
        return time.monotonic()

    def close(self):
        self.port.closePort()


class FakeBus:
    """Simulated servos on a virtual clock: sleep() advances time instantly, so tests run fast.
    `true_ticks` keeps each servo's unwrapped position, which the fake camera uses as ground truth."""

    def __init__(self, ids, start_ticks=None):
        start_ticks = start_ticks or {}
        self.t = 0.0
        self.s = {i: {"mode": 0, "torque": 0, "goal_pos": start_ticks.get(i, 2048), "goal_vel": 0, "lock": 1,
                      "accel": 0, "pos": float(start_ticks.get(i, 2048)), "vel": 0.0} for i in ids}

    def _advance(self, dt):
        for st in self.s.values():
            if not st["torque"]:
                st["vel"] = 0.0
                continue
            if st["mode"] == 1:
                st["vel"] = float(st["goal_vel"])
                st["pos"] += st["vel"] * dt
            else:
                speed = st["goal_vel"] or 3000
                err = st["goal_pos"] - st["pos"]
                step = max(-speed * dt, min(speed * dt, err))
                st["pos"] += step
                st["vel"] = step / dt if dt else 0.0
        self.t += dt

    def true_ticks(self, sid):
        return self.s[sid]["pos"]

    def ping(self, sid):
        return 777 if sid in self.s else None   # STS3215 model number

    def read(self, sid, name):
        self._advance(0.001)   # ~1 ms per transaction on the real bus
        st = self.s[sid]
        if name == "Present_Position":
            return int(round(st["pos"])) % TICKS
        if name == "Present_Velocity":
            return int(round(st["vel"]))
        if name == "Moving":
            return int(abs(st["vel"]) > 0.5)
        if name in ("Present_Load", "Present_Voltage", "Present_Temperature"):
            return {"Present_Load": 0, "Present_Voltage": 55, "Present_Temperature": 25}[name]
        return {"Operating_Mode": st["mode"], "Torque_Enable": st["torque"], "Goal_Position": st["goal_pos"],
                "Goal_Velocity": st["goal_vel"], "Lock": st["lock"], "Acceleration": st["accel"]}[name]

    def write(self, sid, name, value):
        self._advance(0.001)
        st = self.s[sid]
        key = {"Operating_Mode": "mode", "Torque_Enable": "torque", "Goal_Position": "goal_pos",
               "Goal_Velocity": "goal_vel", "Lock": "lock", "Acceleration": "accel"}[name]
        if key == "mode" and st["lock"]:
            raise IOError("EEPROM is locked")
        st[key] = int(value)

    def sleep(self, s):
        self._advance(s)

    def now(self):
        return self.t

    def close(self):
        pass
