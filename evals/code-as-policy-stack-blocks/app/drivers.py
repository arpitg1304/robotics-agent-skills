"""Drivers: one per device. Everything robot specific is read from the device descriptors."""

import math


def _rot_zyx(roll, pitch, yaw):
    """Rotation matrix for rpy applied Z-Y-X: R = Rz(yaw) @ Ry(pitch) @ Rx(roll)."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ]


def dist(a, b):
    return math.sqrt(sum((x - y) ** 2 for x, y in zip(a, b)))


class Arm:
    def __init__(self, rig, name="arm"):
        self.rig, self.name = rig, name
        d = rig.devices[name]
        self.joints = d["joints"]
        self.n = len(self.joints)
        self.lower = [j["lower"] for j in self.joints]
        self.upper = [j["upper"] for j in self.joints]

    def state(self):
        return self.rig.read(self.name)

    def tcp(self):
        return list(self.state()["tcp"])

    def q(self):
        return list(self.state()["position"])

    def ik(self, position, seed=None):
        params = {"position": list(position)}
        if seed is not None:
            params["seed"] = list(seed)
        out = self.rig.call(self.name, "ik", **params)
        return out["position"], out["residual"]

    def move_to(self, position, timeout_ticks=150, tol=0.004, settle_vel=0.02):
        """Command joint targets from IK (seeded with the measured joints) and step until the
        tool is within tol of the target and the joints have slowed, or the timeout.
        Returns (error_m, ticks, ik_residual)."""
        q_target, residual = self.ik(position, seed=self.q())
        q_target = [min(max(v, lo), hi) for v, lo, hi in zip(q_target, self.lower, self.upper)]
        self.rig.write(self.name, position=q_target)
        ticks = 0
        err = dist(self.tcp(), position)
        while ticks < timeout_ticks:
            self.rig.step(1)
            ticks += 1
            s = self.state()
            err = dist(s["tcp"], position)
            speed = max(abs(v) for v in s["velocity"])
            if err < tol and speed < settle_vel:
                break
        return err, ticks, residual


class Gripper:
    def __init__(self, rig, name="gripper"):
        self.rig, self.name = rig, name
        d = rig.devices[name]
        self.open_width = d["open"]
        self.closed_width = d["closed"]
        self.lower, self.upper = d["lower"], d["upper"]
        self.speed = d["speed"]

    def state(self):
        return self.rig.read(self.name)

    def _wait(self, target, timeout_ticks, stop_on_contact=False):
        ticks, last = 0, None
        while ticks < timeout_ticks:
            self.rig.step(1)
            ticks += 1
            s = self.state()
            if stop_on_contact and s["object_detected"]:
                # contact made; let the grip settle a few ticks until the opening stops changing
                if last is not None and abs(s["position"] - last) < 1e-4:
                    break
            elif abs(s["position"] - target) < 1e-3:
                break
            last = s["position"]
        return ticks

    def open(self, timeout_ticks=60):
        self.rig.write(self.name, position=self.open_width)
        return self._wait(self.open_width, timeout_ticks)

    def grasp(self, timeout_ticks=60):
        """Close to the descriptor's closed width; return whether an object is detected."""
        self.rig.write(self.name, position=self.closed_width)
        self._wait(self.closed_width, timeout_ticks, stop_on_contact=True)
        return bool(self.state()["object_detected"])


class Tracker:
    def __init__(self, rig, name="tracker"):
        self.rig, self.name = rig, name
        d = rig.devices[name]
        m = d["mount"]
        assert m["parent"] == "world", m
        self.t = list(m["xyz"])
        self.R = _rot_zyx(*m["rpy"])
        self.rate_hz = d["rate_hz"]
        self.noise_m = d["noise_m"]

    def to_world(self, p):
        R, t = self.R, self.t
        return [sum(R[i][k] * p[k] for k in range(3)) + t[i] for i in range(3)]

    def sample(self):
        return self.rig.read(self.name)

    def locate_all(self, n_fresh=5, max_ticks=60):
        """Average n_fresh fresh samples (new stamp) per object id; return {id: world xyz}."""
        sums, counts, last_stamp, ticks = {}, {}, None, 0
        fresh = 0
        while fresh < n_fresh and ticks < max_ticks:
            s = self.sample()
            if s.get("stamp") != last_stamp:
                last_stamp = s.get("stamp")
                fresh += 1
                for o in s["objects"]:
                    w = self.to_world(o["position"])
                    acc = sums.setdefault(o["id"], [0.0, 0.0, 0.0])
                    for i in range(3):
                        acc[i] += w[i]
                    counts[o["id"]] = counts.get(o["id"], 0) + 1
            if fresh < n_fresh:
                self.rig.step(1)
                ticks += 1
        return {k: [v / counts[k] for v in sums[k]] for k in sums}, fresh, ticks


def move_linear(arm, target, step_m=0.02, tol=0.003, timeout_ticks=200):
    """Move the tool in a straight line (Cartesian waypoints spaced step_m apart), starting from
    the measured tool position. Intermediate waypoints are passed loosely; the last one must
    converge to tol. Returns (error_m, ticks)."""
    start = arm.tcp()
    d = dist(start, target)
    n = max(1, int(math.ceil(d / step_m)))
    ticks = 0
    for i in range(1, n + 1):
        wp = [s + (t - s) * i / n for s, t in zip(start, target)]
        last = i == n
        err, k, _ = arm.move_to(wp, timeout_ticks=timeout_ticks - ticks,
                                tol=tol if last else 0.01, settle_vel=0.02 if last else 1e9)
        ticks += k
        if ticks >= timeout_ticks:
            break
    return dist(arm.tcp(), target), ticks
