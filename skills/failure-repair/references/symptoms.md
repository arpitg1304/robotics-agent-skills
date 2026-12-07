# Symptoms and likely causes

Start from the earliest failing step. These are starting hypotheses, each to be tested.

## Perception and integration

| Symptom | Likely cause | Cheap test |
| --- | --- | --- |
| Large belief error, constant direction | Mount transform not applied, or applied inverted | Transform a known point by hand; compare |
| Large belief error, varies with the object's position | Rotation part of the transform wrong (order of roll, pitch, yaw) | Two objects far apart: does the error rotate? |
| Error of exactly 1000x or 57x | Units (mm vs m, degrees vs radians) | Print raw values with their declared units |
| Estimate lags behind a moving object | Stale samples averaged as fresh | Log sample timestamps |
| Right on one rig, wrong on another | A constant that should come from the descriptor | Search the code for literal offsets and counts |
| Camera-based estimate off after it "worked yesterday" | Camera bumped; calibration stale | Re-check one known marker (see `rig-onboarding`) |

## Motion

| Symptom | Likely cause | Cheap test |
| --- | --- | --- |
| Tool stops short of the target | Fixed wait shorter than the move; joint limit; speed limit | Log tool error at the end of the step |
| Unexpected arm configuration (elbow flips) | IK picked another solution | Seed IK with the current joints; compare solutions |
| Runs out of time budget | Fixed waits, slow moves, unnecessary settle time | Sum step durations; find the largest |
| Safety stop at a consistent step | The planned path crosses the envelope | Plot the planned path against the envelope |

## Grasp and contact

| Symptom | Likely cause | Cheap test |
| --- | --- | --- |
| Never grasped, small belief error | Grasp height, jaw opening, or closing before the tool converged | Tool-to-object offset in the object's frame at grasp |
| Grasped, then slipped while lifting | Lifted before the grip settled; grip force wrong (too hard can squeeze the part out, too soft lets it slide); grasp height | Grip signal over time after closing; in-hand offset right after lifting |
| Slipped or drifted during carry | Grip force (how far the jaws close past first contact); carry distance or time; part off-centre | In-hand offset per mm moved and per second at rest, at two closing targets either side of the current one |
| Part drifts in the jaws and arrives above or below its measured height | Jaws commanded well past first contact (squeezing the part, which a simulator may resolve as drift); hold time | Find the jaw position at first contact; compare drift at small offsets past it |
| Placement off by a constant amount | Part sits off-centre in the fingers | Measure the part in hand before lowering; compensate |
| Placement off in random directions | Position estimate noise; release while still moving | Repeat locate; check speed at release |
| Part bounced or tipped on release | Released too high or while moving | Height above the surface at release |

## Collisions and order

| Symptom | Likely cause | Fix in the plan |
| --- | --- | --- |
| A placed part moved during a later step | Open gripper or carried part swept over it | Place far parts first; approach from the free side; carry height from measured geometry |
| Two parts knocked together at pick | Jaw footprint wider than the gap between parts | Approach angle, narrower opening, or pick order |
| Stack toppled | Placed off-centre on the part below; the held part drifted and arrived high or low; released while moving | Compare the in-hand offset at lift with the one just before release first. Slowing the descent lengthens the hold, which makes drift worse |

## Hardware-only

| Symptom | Likely cause | Cheap test |
| --- | --- | --- |
| Different result on identical trials | Reset differed; lighting; servo heating | Photograph each start; log motor temperature |
| A joint consistently short under load | Servo sag under gravity | Compare commanded vs measured at a few poses |
| Works slowly, fails at full speed | Controller lag, overshoot | Plot commanded vs measured position over time |
