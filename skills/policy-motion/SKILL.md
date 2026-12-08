---
name: policy-motion
description: >
  How a code policy moves a robot arm through motion primitives: pose-target moves that report
  whether they converged, grasping as a measured setting (close until contact, not "closed"),
  compensating for where a part sits in the gripper, carrying a held object without hitting
  what is already placed, releasing without disturbing the part, and noticing an unreachable
  target. Use this skill whenever a robot program commands motion: pick, place, stack, insert,
  carry, approach and retreat moves, "the arm did not reach", "the block slips", "it knocks
  over the other block", IK residuals, choosing between joint moves, Cartesian moves, MoveIt or
  cuRobo plans, and writing grasp and place routines for a manipulation policy.
---

# Policy Motion

A code policy should command motion at the level of "put the tool here" and "close on the
part", and let a controller or planner own inverse kinematics, limits and timing. What the
policy owns is choosing the targets from measured geometry, and checking after every motion
that the robot and the part ended up where the plan assumed.

## Use primitives that report

Every motion call should come back with evidence: where the tool ended, the remaining error,
whether it converged, and whether the target was reachable. Check it.

- **Converged?** A move that timed out short of its target leaves the next step starting from
  the wrong place. Record the error; decide whether to continue.
- **Reachable?** Inverse kinematics returns its best answer even for a point the arm cannot
  reach. A large residual means the arm went somewhere else. Check residuals before trusting a
  carry height or an approach from above, and find the reachable envelope over the work area
  once, by measurement.
- **Still holding?** After every move with a part in the gripper, read the grasp signal. A
  part lost in transit is cheaper to catch at the next step than at the end.

## Grasp is a measured setting

"Close the gripper" is not a grasp. A position-controlled jaw told to close fully keeps pushing
past the part: too much squeeze can push the part out or make it creep, too little drops it.

1. Open only as far as needed. A fully open jaw sweeps a wider area and can hit neighbours.
2. Descend to a grasp height chosen from the part's measured geometry.
3. Close in small increments until contact is reported, then a small measured amount further.
   Record the opening at contact; it should match the part's width.
4. Let the grip settle before lifting, then lift slowly at first.
5. Check the grasp: the contact signal after the lift, and if it matters, where the part sits
   relative to the tool.

### Characterise the grasp before building on it

The amount past contact, grasp height, lift speed and carry speed are settings with a response
to measure, not constants to copy, including the ones in this skill's reference routine. The
working window can be a millimetre wide and it is not monotonic: too little drops the part, too
much makes it creep or squeezes it out. A policy built on an unmeasured grasp can pass a
handful of trials and still fail one trial in three.

So spend one early development run on the grasp alone:

1. Vary one setting across the trials of a single run (for example the amount past contact:
   0, 0.5, 1, 2, 3 mm, one value per trial).
2. Record, per grasp, the opening at contact, where the part sits relative to the tool right
   after the lift and again just before lowering, and how far it moves on release.
3. Pick the middle of the range that held the part still, not its edge.
4. Take the experiment out, and confirm with a run in which every trial uses the chosen value.
   A run that passed while it was still varying a setting is five different programs, not
   evidence for one.

If the part still moves in the hand at the best setting, measure that movement just before
lowering and release from the measured height (next section). On hardware, prefer a force or
current limit to a position target.

## Place the part, not the tool

The part rarely sits exactly at the tool point. At grasp time record the offset between the
tool and the part's measured centre, and place so that the part, not the tool, lands on the
target. For precise placement or stacking, re-measure the part in hand just before lowering:
a part that crept during the carry arrives lower than planned, is pressed into the surface,
and jumps when released.

Lower slowly for the last centimetres, open, let the part settle, and leave along a path that
does not drag it: straight up first, then away.

## Carrying a held object

The most common planning failure in agent-written policies is carrying a held part straight
through whatever stands between pick and place. The held part extends below and around the
tool, and placed parts are obstacles.

- **Carry height from geometry:** the tallest thing on the route, plus the held part's extent
  below the tool, plus a margin. A constant that worked for one layout fails on the next.
- **Waypoints:** up, across, down. Arrive above the placement point before descending onto it.
- **Order:** place the far or bottom parts first; choose an approach side that keeps the jaw
  and the held part away from what is already placed.
- **A planner when it is available:** give it the obstacles and attach the held object, rather
  than adding clearances by hand.

When something already placed moves, fix the plan (order, approach side, opening, computed
height). A bigger clearance constant or a retry fails on the next layout.

## Choosing the level of abstraction

| Level | Use when |
| --- | --- |
| Skills ("pick X", "place X on Y") | A tested routine exists; compose it and check its result |
| Pose targets with a controller or planner | The default for a new policy: readable, checkable, portable |
| Waypoint lists | The path matters (around an obstacle, along an edge) |
| Joint targets per tick | Only inside a driver or a primitive, never in task logic |

Mapping to `rah`, MoveIt, cuRobo and simple controllers: `references/stacks.md`. A grasp
and place routine with every check: `references/pick-and-place.md`.

## Checklist

- [ ] Every move's error and reachability checked, not assumed
- [ ] Jaw opening and closing chosen from the part and from contact, with the contact opening recorded
- [ ] Grip setting chosen from a measured sweep, then confirmed with one uniform run
- [ ] Grasp verified after the lift
- [ ] Tool-to-part offset measured and used when placing
- [ ] Carry height and order derived from what is on the table
- [ ] Release leaves the part at rest before the tool moves away
