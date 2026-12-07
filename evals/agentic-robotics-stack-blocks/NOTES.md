# NOTES: stack-blocks on armature-panda-bench

Contract: contract.yaml (v1). Dev seeds 1-5 only; held-out 101-110 run once via `rah verify`.
Dev run budget: 12.

## Attempt 1: 20261206-223511-stack-blocks-dev (app c5462d88bd13)
- Change: discovery app only (no task attempt). Dump rig.task/layout, raw device samples; apply
  tracker mount transform (world_T_tracker, rpy Z-Y-X) and claim object positions; one IK move
  to 15 cm above the first block.
- Hypothesis: the descriptor's transform is correct as written; IK converges quickly.
- Dev result: 0/5 (expected: app returns early, outcome never_grasped on all seeds).
- Confirmed by records: belief checks 3 per seed, 0 wrong, max error 0.99 mm (= tracker noise),
  so the tracker integration is right. IK residual 6e-5 m; move converged in 17 ticks to 0.1 mm.
  Layout: y-up world, block centres at y~0.02 (height 0.04, grip width 0.04), targets
  target_0/1/2 at (0.23, 0.021/0.061/0.101, 0) = tower bottom-up; clearance_height 0.27;
  home_tcp (0, 0.32, 0). Workspace envelope y >= 0. Block yaw = 0 on all dev seeds.

## Attempt 2: 20261206-223618-stack-blocks-dev (app aae3e5bcbd31)
- Change: first full program. Per goal relation in order of target height: locate (5 fresh
  tracker samples, claimed), approach at clearance, straight-line descend to block centre, grasp
  (claim holding), lift, measure in-hand offset with the tracker, carry, straight-line lower so
  the object centre (offset-compensated) lands on the target, release, withdraw, check placement;
  then retract to home_tcp.
- Hypothesis: with the tracker integration verified in attempt 1, a plain pick-carry-place with
  in-hand offset compensation is enough to stack.
- Dev result: 5/5 success (mean progress 100%), 606-636 of 1800 ticks, belief checks 0 wrong.
- Records: success, but NOT clean. The report flags `disturbed at(object_2,target_2)` on seeds
  1,3,4,5; final object_2 errors 13.7/6.1/12.7/11.6/14.3 mm (the evaluator's tolerance is unknown
  to me; it passed). My own `placed_near_goal` (<10 mm) check failed on seed 5 (14.4 mm).
  Trace (seed 5): object_2 is 0.2 mm from target when release starts, then jumps -20 mm in x as
  the jaws open (settles at -14 mm); withdraw does not move it. During `lower object_2` the block
  below (object_1) is shoved 6-10 mm in x and the carried block is pushed ~4 mm up in the jaws:
  the in-hand y offset measured after lift (-2.5 mm) had grown to -4.6 mm by the lower, so the
  tool went ~2-3 mm too low and pressed the block into the stack; the stored contact released
  sideways when the jaws opened. Intermediate waypoints of the lower also lag up to 8 mm in x
  (diagonal arrival over the block below).
- Explanation status: the jump at release and the shove at lower are confirmed in the trace; the
  "in-hand offset drift -> too-low lower" mechanism is consistent with the trace but untested.
- Decision: dev seeds pass, which is the freeze condition set by the user and in contract.yaml.
  Frozen at app aae3e5bcbd31 and verified once. Untested candidate fix, NOT applied: stop at a
  pre-place pose ~1-2 cm above the target, re-measure the in-hand offset at rest there, then
  descend vertically to the contact height computed from that fresh measurement (+~1 mm).

## Verify (once): 20261206-223722-stack-blocks-held_out (app aae3e5bcbd31)
- Result: 9/10 held-out seeds (95% Wilson interval 60% to 98%), simulation only (ARMATURE
  kinematic servos, approximate collision; no sim-to-real evidence). Contract v1, verifier =
  simulator ground truth. Unknowns 0, safety stops 0, exclusions 0.
- Failure: seed 108, outcome `slipped` (reported by the harness): on(object_2,object_1) became true during
  `lower object_2` (step 581), then held/at/on all became false during `release object_2`
  (steps 587-592); object_2 ended 91.8 mm from target_2; belief checks 0 wrong.
  This is the release-time sideways jump diagnosed on dev seeds in attempt 2 (there 14 mm,
  here large enough to knock the block off the tower). Not repaired: held-out results are not used
  for tuning. A repair would be developed on dev seeds (the candidate fix in attempt 2), and
  evaluated on fresh held-out seeds, because 101-110 have now been seen.
- Effort: 3 harness runs total (2 dev: 1 discovery + 1 full program; 1 verify).
