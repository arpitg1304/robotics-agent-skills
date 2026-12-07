# Lessons: armature-panda-bench

Durable facts learned about this rig while building applications. Read before starting a
task; add to it when a run teaches you something the device descriptors did not say.

- Tracker mount transform from the descriptor (world_T_tracker, rpy Z-Y-X, pitch 45 deg) is
  correct as written: belief error <= 1 mm (the stated noise). World is y-up.
- Arm IK (fixed top-down tool) converges a 15 cm move in ~17 ticks at 30 Hz.
- The block's in-hand y offset changes between lift and place (~2 mm more sag); a place height
  computed from the lift-time offset presses the carried block into the stack, shoves the block
  below, and the block jumps sideways (up to 20 mm) when the jaws open. Re-measure in hand just
  before the final descent.
- Straight-line moves with loose (1 cm) intermediate waypoints lag several mm laterally; arrive
  above a placement point before descending onto a stack.
- The episode ends (EpisodeOver) as soon as all goal relations hold, often mid-withdraw.
