"""Derive evaluator evidence from complete, ordered MuJoCo state frames."""
from math import dist


def _relative(position, link):
    """Rotate the hand-to-part vector by the conjugate hand quaternion (xyzw)."""
    v = [a - b for a, b in zip(position, link["position"])]
    x, y, z, w = link["quaternion"]
    def cross(a):
        i, j, k = a
        return [z*j - y*k, x*k - z*i, y*i - x*j]
    u = cross(v)
    return [p + 2 * (w * q + r) for p, q, r in zip(v, u, cross(u))]


def build_inspection(frames, report, *, seed, marks=None):
    if not frames:
        raise ValueError("An inspection needs at least one state.")
    first = frames[0]
    panda = first["robot"] == "panda"
    jaws = ["left_finger", "right_finger"] if panda else ["gripper", "moving_jaw_so101_v1"]
    rows, findings = [], []
    tracked = before = anchor = acquired = None
    peak = 0.0
    for tick, frame in enumerate(frames):
        if (frame["step"] != tick or frame["modelHash"] != first["modelHash"] or
                frame["robot"] != first["robot"] or (tick and frame["stamp"] <= rows[-1]["stamp"])):
            raise ValueError("Expected one continuous episode with a stable model and ordered timestamps.")
        held = frame["heldObject"]
        hand = next(l for l in frame["links"] if l["name"] == ("hand" if panda else "gripper"))
        parts = {o["name"]: o for o in frame["objects"]}
        def loads(name):
            return [sum(c["normalN"] for c in frame["contacts"] if {c["a"], c["b"]} == {name, jaw})
                    for jaw in jaws]
        loss = before is not None and held != before
        if loss:
            part = parts[before]
            slip = dist(_relative(part["position"], hand), anchor)
            kind = "release" if frame["gripperOpen"] else "closed_grasp_loss"
            findings.append(dict(kind=kind, step=tick, stamp=frame["stamp"], object=before,
                                 mark=frame["mark"], acquiredStep=acquired, slipM=slip, peakHeldSlipM=peak,
                                 heightM=part["position"][1], gripperOpen=frame["gripperOpen"],
                                 jawLoadsN=loads(before), previousJawLoadsN=rows[-1]["jawLoadsN"]))
        if held and held != before:
            tracked, acquired, peak = held, tick, 0.0
            anchor = _relative(parts[held]["position"], hand)
        slip = None
        if held or loss:
            slip = dist(_relative(parts[tracked]["position"], hand), anchor)
            peak = max(slip, peak)
        rows.append(dict(frame, held=held, trackedObject=tracked, jawLoadsN=loads(tracked) if tracked else None,
                         slipM=slip, acquiredStep=acquired if held or loss else None,
                         jointError=[a-b for a,b in zip(frame["target"], frame["q"])]))
        before = held
    for event in findings:
        # Stop at reacquisition rather than attributing a later motion to this loss.
        low = event["heightM"]
        event["dropStep"] = event["step"]
        for row in rows[event["step"]+1:event["step"]+16]:
            if row["held"] == event["object"]:
                break
            height = next(o["position"][1] for o in row["objects"] if o["name"] == event["object"])
            if height < low:
                low, event["dropStep"] = height, row["step"]
        event["dropM"] = event["heightM"] - low
    losses = [f for f in findings if f["kind"] == "closed_grasp_loss"]
    focus = max(losses, key=lambda f: f["dropM"])["step"] if losses else rows[-1]["step"]
    return dict(format="armature-inspection", version=1, audience="evaluator", seed=seed,
                robot=first["robot"], modelHash=first["modelHash"], outcome=report["outcome"],
                focusStep=focus, frames=rows, marks=marks or [], events=report.get("events", []),
                findings=findings, jaws=jaws, uncertainty=[
                    "A hold requires contact on both jaws. Losing it with a closed jaw is evidence of contact loss, not proof of the cause.",
                    "Slip is block-centre motion relative to the hand since acquisition. It can include rolling or compliance.",
                    "Drop measures the next 15 ticks or until reacquisition. Other contacts can affect it.",
                    "Poses use integrated state. Loads, normals and actuator torques sample the last solver substep and are uncalibrated.",
                    "Camera previews reconstruct Studio geometry at the recorded poses. They are not policy sensor images."])
