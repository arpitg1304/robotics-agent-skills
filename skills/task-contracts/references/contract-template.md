# Contract template and examples

The format is not important; being explicit is. YAML keeps it readable and machine-checkable.

## Template

```yaml
contract_version: 1
name: <short-name>
instruction: "<the user's request, in their words>"

objects:                 # names the relations refer to
  <name>: {description: "...", count: 1}

goal:                    # every relation must hold at the end, at rest
  - rel: <relation>(<a>, <b>)
    tolerance: "<what counts as holding>"
at_rest: {settle_seconds: 1.0}

verifier:
  primary: <ground_truth | measurement | vision_judge | human>
  how: "<the exact check, e.g. script, prompt, question to the person>"
  known_error: "<measured or estimated false-success and false-failure rates, or 'not yet measured'>"
  unknown_when: "<conditions in which the verifier cannot decide>"

outcomes: [success, failure, unknown, safety_stop]

budget: {seconds: 60}
initial_conditions: "<what the start looks like and how it varies>"
reset: "<who or what resets, and how to check it>"

trials:
  development: [<seeds or layout ids>]
  held_out: [<seeds or layout ids>]       # chosen now; not used during development

safety_stop_when:
  - "<condition>"
```

## Example: pick and place on hardware

```yaml
contract_version: 1
name: red-block-to-x
instruction: "Put the red block on the X."
objects:
  block_red: {description: "2x2 red brick, 16 mm"}
  target_x: {description: "taped X on the mat, 40 mm across"}
goal:
  - rel: on(block_red, target_x)
    tolerance: "block centre within 15 mm of the X's centre, block flat (not on an edge)"
  - rel: gripper_open
  - rel: arm_at(home)
    tolerance: "each joint within 0.05 rad of home"
at_rest: {settle_seconds: 1.0}
verifier:
  primary: measurement
  how: "scripted check on one overhead frame taken after the arm is home: block centroid vs X centre in table coordinates"
  known_error: "not yet measured; audit 20 trials against a person's judgement before trusting it"
  unknown_when: "block occluded, or detection confidence below threshold"
outcomes: [success, failure, unknown, safety_stop]
budget: {seconds: 60}
initial_conditions: "block anywhere in the 20 x 15 cm pickup area, any yaw; X fixed"
reset: "operator places the block on the next layout photo and confirms"
trials:
  development: [L01, L02, L03, L04, L05]
  held_out: [H01, H02, H03, H04, H05, H06, H07, H08, H09, H10]
safety_stop_when:
  - "any part of the arm below the table plane"
  - "operator presses stop"
```

## Example: a gesture (no objects)

```yaml
contract_version: 1
name: wave
instruction: "Wave at me."
goal:
  - rel: performed(wave)
    tolerance: "wrist oscillates at least 3 times with amplitude >= 15 degrees, tool above 10 cm throughout"
  - rel: arm_at(start_pose)
    tolerance: "each joint within 0.03 rad of where it started"
verifier:
  primary: measurement
  how: "computed from the recorded joint trace, not from the program's own log"
  known_error: "trace is exact to encoder resolution"
  unknown_when: "trace missing or truncated"
outcomes: [success, failure, unknown, safety_stop]
budget: {seconds: 30}
trials:
  development: [1, 2, 3]
  held_out: [4, 5, 6, 7, 8]
```

## Example: simulation with ground truth (rah)

In `rah`, a task plus its evaluator is most of a contract: an instruction, goal relations, dev
and held-out seeds, a step budget, and an evaluator on simulator ground truth that the app
cannot see. `rah show task <name>` prints the manifest, but goal relations appear there only
when the task defines its own; otherwise the evaluator's built-in goal applies. Either way the
goal the run is scored on, with the targets, is in `rig.task["layout"]["goal"]` at run time.
Print it in a first run that moves nothing, and copy it into the contract as seen. Do not guess
its form. What is left to write down is what the harness does not say: how unknowns would arise
(they don't in simulation), and the acceptance bar agreed with the user ("at least 9 of 10
held-out seeds").
