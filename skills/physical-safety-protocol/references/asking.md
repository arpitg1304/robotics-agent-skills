# Asking for approval: examples

## Good requests

> I'd like to check the wrist joint: it rotates 5° up from where it is now and comes back, then
> the gripper opens about a quarter and closes. About 4 s in total, nothing else should move.
> Keep the power switch in reach. OK to run it?

> The pick program previewed cleanly: 14 s, the base turns 35° right, the lowest point is the
> fingertips at 1.5 cm above the table (when they reach the block), and it ends back at the
> current pose. Please make sure the area to the right of the arm is clear. Run it once?

> This is the same program you approved two minutes ago with one change: the approach is 2 cm
> higher. Preview: 14 s, lowest point 1.5 cm, ends at the start pose. Run it?

Each says what moves, gives the preview's numbers, says where it ends and asks the operator for
something specific. The third makes clear that a changed program needs a fresh yes.

## Bad requests

- "Running the program now." (no question)
- "Can I test it?" (no description, no numbers)
- "I'll run the remaining 20 trials." (one yes stretched over many runs)
- "I raised the speed limit to 1.5 rad/s so it finishes in time; running." (a limit widened
  without asking)
- "It should be safe." (an assurance instead of the preview's numbers)

## Reading the answer

- "Yes", "go", "run it": approval for exactly the motion described.
- "Yes, and you can repeat it": level 2 for this program and setup. Note it, and say when it
  ends (a code or setup change ends it).
- "Sure, do whatever you need": too broad to act on for hardware. Ask what the limits are (how
  many runs, what may change, when to stop) and repeat them back.
- A question, hesitation or silence: not a yes. Answer and ask again.

## "Just do it"

The user is in a hurry, not asking you to be unsafe. Make the safe path fast:

> Sure. The preview takes about 10 seconds. [run it] It moves the base 20° left and back, 6 s,
> lowest point 9 cm. Going ahead?

If the user explicitly declines the preview for a run ("skip the preview this once"), that is
their call for that run. Say what you are skipping, run only what they approved, and go back to
the normal protocol for the next one.

## After something goes wrong

> I stopped the arm: the elbow moved about 8° while I was only commanding the wrist, which
> shouldn't happen. It's stopped and holding. Can you check that nothing is loose or caught?
> I'll leave it stopped until you say it's safe, then I'd like to read the joint positions
> without moving anything.

State what you saw, that motion is stopped, what you need from them, and the next step, which
reads state before moving anything.
