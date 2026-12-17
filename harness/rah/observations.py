"""Observation contract for the restricted benchmark worker.

Tracker tasks publish a cell drawing (goals, target centres and part dimensions).
Starting and current object poses, exact orientations and evaluator state are
private. Only the mounted sensor supplies sampled object positions. Other
profiles describe separate tracks and require dedicated runners.
"""

from dataclasses import dataclass


@dataclass(frozen=True)
class ObservationProfile:
    devices: frozenset[str]
    resets: int | None


PROFILES = {
    "tracker": ObservationProfile(frozenset({"arm", "gripper", "tracker"}), 0),
    "vision": ObservationProfile(frozenset({"arm", "gripper", "rgb"}), 0),
    "privileged": ObservationProfile(frozenset({"arm", "gripper", "world"}), None),
}


def benchmark_profile(request, rig):
    """Only the verifier supplies this envelope. Legacy Studio requests omit mode."""
    if "mode" not in request:
        return None
    if request["mode"] != "tracker":
        raise ValueError("The benchmark worker supports tracker mode only.")
    if set(request) != {"mode", "compact", "readBudget", "source", "project"} or request["compact"] is not True:
        raise ValueError("Expected a compact benchmark request without overrides.")
    budget = request["readBudget"]
    if type(budget) is not int or not 1 <= budget <= 64:
        raise ValueError("Invalid tracker read budget.")
    if (rig["name"] != "armature-panda-bench" or rig["robot"] != "panda"
            or rig["backend"]["type"] != "armature" or set(rig["peripherals"]) != {"tracker"}):
        raise ValueError("Benchmark requires the Armature Panda tracker rig.")
    return PROFILES["tracker"]


def _fields(data, *names):
    return {name: data[name] for name in names}


def tracker_context(context):
    """Construct the policy view explicitly so newly added metadata stays private."""
    layout = context["task"]["layout"]
    devices = context["devices"]
    if set(devices) != PROFILES["tracker"].devices or layout.get("objective") != "placement-v1":
        raise ValueError("Expected the tracker devices and placement-v1 objective.")
    tracker = devices["tracker"]
    if tracker["type"] != "object_tracker" or not tracker["noise_m"] > 0:
        raise ValueError("Expected noisy tracker observations.")
    return {
        "task": {
            **_fields(context["task"], "control_hz", "step_budget"),
            "layout": {
                **_fields(layout, "frame", "clearance_height_m", "home_tcp"),
                "goal": [_fields(g, "rel", "a", "b") for g in layout["goal"]],
                "targets": [_fields(t, "name", "position") for t in layout["targets"]],
                "parts": [_fields(p, "name", "tracker_id", "dimensions_m", "grip_width_m", "height_m")
                          for p in layout["parts"]],
            },
        },
        "devices": {
            "arm": _fields(devices["arm"], "type", "control_hz"),
            "gripper": _fields(devices["gripper"], "type", "unit", "open", "closed", "lower", "upper", "speed"),
            "tracker": {
                **_fields(tracker, "type", "frame", "rate_hz", "noise_m"),
                "mount": _fields(tracker["mount"], "xyz", "rpy"),
            },
        },
    }


def tracker_sample(device, sample):
    if device == "tracker":
        # The adapter adds noise to positions only. Its quaternion is exact.
        return {**_fields(sample, "stamp", "frame"),
                "objects": [_fields(o, "id", "position") for o in sample["objects"]]}
    if device == "arm":
        return _fields(sample, "stamp", "position", "velocity", "tcp")
    if device == "gripper":
        return _fields(sample, "stamp", "position", "object_detected")
    raise ValueError("Device unavailable in tracker mode.")
