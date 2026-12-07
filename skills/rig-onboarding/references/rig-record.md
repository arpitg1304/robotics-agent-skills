# The rig record

A short human-readable file plus a machine-readable one. Later sessions read it first; every run
cites its version.

## rig/record.md (template)

```markdown
# Rig record: <name>  (version 3, sha256 1a2b3c4d)

Brief (operator, 2026-01-14): "SO-101 follower clamped to the desk, leader arm plugged in too,
a webcam overhead and a small camera on the wrist."

## Devices
| Device | Path | Role | Measured |
| --- | --- | --- | --- |
| Follower arm | /dev/serial/by-id/usb-1a86_...-if00 | robot | 6 joints, bus read 210 Hz, all positions in range |
| Leader arm | /dev/serial/by-id/usb-1a86_...-if00 | teleop only, not driven | present |
| Camera | /dev/v4l/by-id/usb-046d_...-video-index0 | overhead (seen: dark mat, arm base at bottom edge) | 30 fps, frame age 40 ms, exposure OK |
| Camera | /dev/v4l/by-id/usb-...-video-index0 | wrist (seen: jaws in the lower third) | 30 fps, frame age 35 ms, slightly dark |

## Motion check (approved by operator)
wrist_flex +5.0° commanded: moved +4.6°, returned to within 0.3°. Other joints < 0.2°.
Gripper 25% open and closed: OK. Wrist camera view shifted as expected.

## Ready
- Joint-space motions, gestures, reading cameras.

## Not ready
- Table coordinates: camera-to-table calibration not done.

## History
- v3 2026-01-14: wrist camera remounted; motion check repeated.
- v2 2026-01-10: overhead camera added.
- v1 2026-01-09: first onboarding.
```

## rig/rig.json (fields)

```json
{
  "name": "desk-so101",
  "version": 3,
  "brief": "SO-101 follower clamped to the desk, ...",
  "devices": {
    "arm": {"kind": "arm", "driver": "...", "port": "/dev/serial/by-id/...",
            "joints": ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"],
            "units": "rad", "calibration": "follower_a"},
    "gripper": {"kind": "gripper", "units": "percent"},
    "overhead": {"kind": "camera", "path": "/dev/v4l/by-id/...", "role": "overhead",
                 "resolution": [640, 480], "fps": 30},
    "wrist": {"kind": "camera", "path": "/dev/v4l/by-id/...", "role": "wrist"}
  },
  "safety": {"max_joint_speed_rad_s": 0.5, "floor_height_m": 0.0},
  "checks": {"motion": {"joint": "wrist_flex", "commanded_deg": 5.0, "moved_deg": 4.6,
                        "residual_deg": 0.3, "crosstalk_max_deg": 0.2, "approved": true}}
}
```

Compute the hash over the JSON with keys sorted, so the same setup always gives the same hash.
Store the history as an append-only log (one JSON line per version) rather than overwriting.

## What does not belong in it

Secrets, network credentials, and anything personal about the operator. Machine-specific paths
are fine in the rig's own directory but should not be committed to a shared repository.
