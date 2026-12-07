---
name: policy-perception
description: >
  How a code policy turns camera data into object positions it can act on: choosing a view,
  getting segments or detections, deciding which segment is which object, back-projecting depth
  with calibration into the world frame, estimating a grasp point with a known error, and
  handling "not found" and occlusion. Use this skill whenever a robot program has to find
  objects from RGB, depth, masks or detections: "locate the block from the camera", "which
  object is the red one", "get the pose from the depth image", wrong or jittery object
  positions, grasps that miss by a constant offset, an arm blocking the camera, or wiring
  Grounding DINO, SAM, depth and pose estimators into a manipulation policy. Covers simulated
  RGB-D (rah camera rigs) and real perception stacks.
---

# Policy Perception

Perception is the stage that fails first. A motion planned from a position that is 2 cm wrong
fails at the grasp, and the failure shows up three steps later looking like a grip problem. So
treat every estimate as a measurement with an error, say what would make it wrong, and check it
before acting on it.

## The pipeline

```text
look ──> segment ──> identify ──> back-project ──> clean ──> estimate ──> check ──> claim
```

1. **Look from a view that sees the objects.** The arm occludes an overhead camera whenever it
   is over the workspace. Before a look that matters, move the arm out of the camera's view
   (measure where "out of view" is: count robot pixels over the work area), and look again
   after every action that moves things. A wrist camera sees what the overhead one cannot, but
   only from where the tool is.
2. **Segment.** Get pixels grouped by object: instance masks from a segmenter, or the
   class-agnostic segments a simulator provides. Segments say which pixels belong together,
   not what they are. Their IDs carry no meaning and may change between episodes.
3. **Identify.** Decide which segment is which object from what the task tells you: appearance
   (colour), size, position, or a detector's label. Compare colour by hue, not raw RGB:
   lighting washes colours out, so a rendered "terracotta" can be nearer in RGB to pale green
   than to its own reference. Assign each segment to at most one object, and keep the match
   score: a poor best match usually means the object is hidden, not that the best candidate
   is it.
4. **Back-project.** For each pixel with valid depth, `X = (u + 0.5 - cx) * Z / fx`,
   `Y = (v + 0.5 - cy) * Z / fy`, then transform by the camera's pose into the world frame. Use
   the calibration that came with the image, check which axis is up, and remember depth is
   along the optical axis, not range.
5. **Clean.** Drop edge pixels (depth there mixes the object with what is behind it), points
   that belong to the robot, and outliers.
6. **Estimate the point you will act on.** For a top-down grasp of a box-like part, the centre
   of the top face is the robust choice: take the points near the segment's highest point, fit
   a box, use its centre, and put the grasp height at top minus half the part's known height.
   The plain centroid of all visible points is biased toward the sides the camera sees and
   toward whatever part is not occluded.
7. **Check.** Is the segment's size plausible for the part? Is the estimate on the bench and
   inside the workspace? Does a second look agree?
8. **Claim.** State the estimate so the harness or a verifier can score it
   (`step-structured-programs`). A wrong claim with a failing grasp is a perception bug; a
   right claim with a failing grasp is not.

Code for each stage on `rah` camera rigs, and the mistakes each one prevents:
`references/pipeline-on-rah.md`.

## "Not found" is a result

A detector asked for "the ring" always returns its best box. A matcher always returns its
nearest segment. Give every lookup a way to say no: a minimum match score, a minimum pixel
count, a plausibility check on size. When an object is not found, the right responses are to
move the arm away and look again, look from another camera, or stop and report; never to act
on the best wrong candidate.

## Frames

Write down the frame of every quantity: pixel, camera optical, camera mount, world, object.
Most constant-offset bugs are a transform applied twice, not at all, inverted, or in the wrong
order. Test a transform on one point whose answer you know (a target position from the task
layout projected into the image should land on the target).

## After acting, look again

A position measured before a grasp is stale after it. Re-perceive when the result matters:
after a release, to verify placement; after a failed grasp, to see where the part went; before
placing on something that may have moved. Checking with the camera, not with what the program
intended, is what makes a policy's "done" trustworthy (`policy-monitoring`).

## Real perception stacks

How this maps to Grounding DINO or OWL-style detection, SAM-style segmentation, depth sensors,
pose estimators and point trackers, and the failure modes each adds: `references/real-stacks.md`.

## Checklist

- [ ] The arm is out of the camera's view for every look that matters
- [ ] Each object matched to one segment, with a score and a "not found" exit
- [ ] Back-projection uses the image's own calibration; frames written down
- [ ] Edge pixels and robot points removed before fitting
- [ ] Grasp point from the top face (or another feature chosen for a reason), not a raw centroid
- [ ] Estimates claimed, and re-measured after anything that moves the object
