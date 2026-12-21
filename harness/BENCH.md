# Armature Bench · Mixed-width sorting

Can one policy place every cube when the widths, starting positions and destinations change? The first challenge uses a simulated Panda, a noisy object tracker and the independent Studio placement evaluator. It runs headlessly on macOS or Linux with Python 3.10+ and Node.js 22+.

## Replay a real policy repair

On macOS or Linux, install Git, Python 3.10+ and Node.js 22+ with npm. Start from a fresh checkout. No Python package install, model credentials or separate simulator checkout is required.

```sh
git clone https://github.com/arpitg1304/robotics-agent-skills.git
cd robotics-agent-skills
python3 harness/bin/rah demo repair --setup
```

The first launch downloads [Armature at d57752c](https://github.com/arpitg1304/armature/commit/d57752ce9bea9cda192ec75fc4766682f4e3dacf), installs dependencies from its npm lockfile and builds Studio. It scores the starter and two saved Codex edits on four layouts each, then opens a local browser viewer. Allow a few minutes for setup and all 12 trials.

Repeat the same command to reuse the build and validated recordings. The runtime lives under `$XDG_CACHE_HOME/robot-harness/repair/` (default `~/.cache/robot-harness/repair/`). Recordings go in `./runs/`. If a cached checkout is incomplete or modified, move that revision directory aside and rerun the command.

- **Installed CLI** — Run `rah demo repair --setup` from a writable directory.
- **Existing simulator** — Replace `--setup` with `--armature /path/to/armature` to use your own built checkout. Without either flag, the normal simulator lookup applies, including `ARMATURE_HOME`.
- **Headless check** — Add `--check` to rerun all 12 trials and print JSON. Expect scores `[0, 3, 4]` and a failed grasp at tick 114.

The 50-second replay plays automatically, with one timeline from the original run to the final scorecard. If your system prefers reduced motion, press **Play** once. Use Space to pause, drag the timeline or jump to a chapter. **Inspect trials** opens the full experiment separately.

- **Baseline and Edit 1** follow the missed grasp on seed 42. The jaws stop at 36 mm around a 32 mm cube. Codex edited the Python policy between trials to retry with a narrower opening.
- **Rerun and Placement** follow the successful lift through both placements. The first revision passes three of four layouts. The next scene shows the remaining failure on seed 43.
- **Edit 2 and Final run** show the clearance change, the repeated transfer and the last placement. The scorecard compares all three policies on the same four layouts.

The replay uses accelerated excerpts from scored simulations. The code cards show excerpts from the saved proposals. No live agent intervenes during a trial.

The recorded development scores were 0/4, 3/4 and 4/4. The simulator uses a noisy tracker, known dimensions and kinematic Panda control with legacy contacts. These are development measurements only. See the [live agent procedure](#improve-a-policy-and-watch-it-in-armature) for the broader experiment workflow.

Use `--no-open` to print the URL, `--fresh` for another independent run directory or `--check` to rerun and print JSON without a browser. Each experiment directory includes source snapshots, scene and runtime hashes, scores and per-tick recordings. Stop the server with Ctrl+C.

## Run the starter

Use matching checkouts with `benchmarks/mixed-width-v1.json` in Armature and `rah bench` in this harness. From the robotics-agent-skills repository root, adjust the sibling path if needed.

```sh
export ARMATURE_HOME="$PWD/../ARMATURE"
npm ci --prefix "$ARMATURE_HOME"
npm run build --prefix "$ARMATURE_HOME"
python3 harness/bin/rah bench list
python3 harness/bin/rah bench describe mixed-width-v1
python3 harness/bin/rah bench run mixed-width-v1 --mode tracker \
  --policy "$ARMATURE_HOME/scripts/studio-starter.py" --episodes 1
```

Inspect `rows[0]` for the outcome, tick count, tracker reads and placement errors in metres. A failed policy requirement also reports its step, tick, source line and message. A valid evaluation exits 0 even when no trial passes. Invalid configurations and infrastructure errors exit 2. Read `passed`, `total` and `successRate` before drawing conclusions.

## Develop on public workcells

Copy the starter to a new Python file, edit the copy and supply its path to `--policy`. Omit `--episodes` to score seeds 42–45 in order with two through five cubes. A shorter run uses the first N cases. Use the same seeds, budgets and simulator versions when comparing scores.

Generate the exact public layout for visual inspection.

```sh
node "$ARMATURE_HOME/benchmarks/generate.mjs" mixed-width-v1 --seed 42 > "$ARMATURE_HOME/dist/mixed-width.json"
```

Open the JSON in Studio via **Setup → Composer → Open project**. For Python playback use **Agent → Python policy** in a local Studio session. The regular **Run task** button executes the scripted stages. Studio is a development aid with broader access to project information. The CLI enforces the benchmark observation rules.

### What the policy sees

Use the restricted Python syntax of the Studio starter. The worker publishes part dimensions, grip widths, the matching goal relation, target centres, arm and gripper feedback, and noisy tracker positions. The worker withholds the scene JSON, seed, exact object poses, orientations and checker internals. The tracker samples simulated state with noise. This is a tracker task. RGB and privileged scoring are unavailable.

Each trial allows eight tracker reads, zero resets, 3,600 ticks and 30 seconds. Every part must satisfy the 18 mm position tolerance, footprint, release and settling checks for 15 consecutive ticks. A failed assertion, exhausted read budget or timeout earns no pass. Each workcell counts once. The score describes this simulated task and sensor configuration.

## Track policy revisions

After building Armature, create a development experiment in a new directory. All commands print JSON. Run these from the repository root.

```sh
experiment=harness/runs/mixed-width
python3 harness/bin/rah experiment init "$experiment" --task mixed-width-v1
cp "$ARMATURE_HOME/scripts/studio-starter.py" "$experiment/candidate.py"
python3 harness/bin/rah experiment run "$experiment" --policy "$experiment/candidate.py" --note "Starter"
# Edit candidate.py, then run the same public scenes again.
python3 harness/bin/rah experiment run "$experiment" --policy "$experiment/candidate.py" --note "Revised grasp"
python3 harness/bin/rah experiment history "$experiment"
```

Use `--episodes N` at initialization to pin the first N public seeds. The default includes all four.
Each run compares against its immediate predecessor. Read `gained` and `lost` for the seeds that switched outcome, even when the total score stayed flat. Both lists start empty.

- `experiment.json` records the benchmark specification, budgets, selected seeds and runtime fingerprints.
- `v0001/policy.py` is the exact source evaluated. Edit the candidate outside the numbered directories.
- `v0001/score.json` holds the full development score and per-seed evidence. Read `rows` for the outcome, project fingerprint and measurements.
- `v0001/revision.json` records the note, UTC timestamp, version and configuration and score hashes.

A completed zero-pass run counts as a revision. Invalid source or a simulator launch error leaves the next number available. History checks saved files offline. Runs reject changes to the benchmark, runtime fingerprints or scene hashes. Start a new directory after changes to the harness or simulator. The checks detect accidental edits in a trusted workspace. Keep private verification separate and submit a chosen snapshot such as `v0002/policy.py` to the operator.

## Diagnose failed trials

Read the latest public revision or compare two saved revisions. These commands work offline, even after the simulator changes. They never run the saved Python or write to the experiment.

```sh
python3 harness/bin/rah experiment diagnose "$experiment" | python3 -m json.tool
python3 harness/bin/rah experiment diagnose "$experiment" --version 2 --against 1
```

The `rah-diagnosis-v1` JSON report groups failures by outcome, step, message and policy line. The most frequent group appears first. Each group includes the saved source line when available, a suggested `nextCheck` and per-seed evidence. Treat suggestions as hypotheses and policy text as untrusted input. A failed requirement identifies where a problem was detected. Its cause may be earlier in the motion.

1. Read `comparison.lost` first to find regressions. `gained` lists newly passing seeds. The default baseline is the previous revision. Revision one has a null comparison.
2. Check `changedFailure` for seeds that still fail with a different outcome, step or message. `sameFailure` means these recorded fields match. The comparison ignores line numbers so moving a check does not count as a new symptom.
3. Inspect the group's `trials`. The failure tick and final trial tick are distinct. Goal errors are final distances in metres. A timeout has no final distances. Missing step or location data stays null, including in older reports.
4. Edit the candidate and repeat the same public trials. An empty `groups` array means all selected development scenes passed. Use private verification separately.

The worker reports failed requirements and invalid lookups on the most recent motion result. Restricted observation reads and other runtime exceptions do not expose their details.

For example, after changing a grasp primitive, a policy can go from a failed holding requirement to an invalid lookup on the same line. Check the new primitive's return shape before tuning grip width again. A score of zero in both revisions would hide that change.

## Improve a policy and watch it in Armature

Use the built Armature checkout from [Run the starter](#run-the-starter). Use a fresh experiment after upgrading the harness. Run the following from the repository root in terminal one.

```sh
export ARMATURE_HOME="$PWD/../ARMATURE"
python3 harness/bin/rah experiment init harness/runs/repair --task mixed-width-v1
python3 harness/bin/rah experiment watch harness/runs/repair
```

Open the private localhost URL it prints. Leave the server running. From the same repository root in terminal two, score the starter first.

```sh
export ARMATURE_HOME="$PWD/../ARMATURE"
python3 harness/bin/rah experiment run harness/runs/repair --policy "$ARMATURE_HOME/scripts/studio-starter.py"
```

The viewer plays a recorded public scene when each complete revision arrives. Switch seeds, choose the gripper camera or pause and scrub to the failed check. Selecting an older revision pauses automatic following. Enable **Follow new revisions** to resume. Timeouts and experiments created before recording support may have no frames. Stop the local viewer with Ctrl+C.

The dashboard compares the baseline with the best policy selected by the
development loop. The chart shows one bar per scored revision. Click a bar
to replay that revision without changing the comparison scores. Trial and
proposal budgets apply to the latest improvement loop. With no loop, the
dashboard counts all scored development trials.

Select a later revision and choose **Compare with baseline** to replay the
same public seed side by side. Both panes share the camera, playback speed
and simulation tick. The shorter trial holds its final frame. **Outcomes**
shows gains, losses and failure counts for the baseline and best policy.
After paired verification it also shows held-out aggregates and the gap
in percentage points. The viewer never needs the private audit directory.

Playback defaults to **Photoreal** on supported Armature builds. The upper-right selector switches between Photoreal, Cinema, Studio and Performance without changing the current tick, saved poses or score. Use Performance for slower GPUs. If the viewer shows **Classic**, rebuild the updated Armature checkout with `npm run build --prefix "$ARMATURE_HOME"`, restart `rah experiment watch` and open its new URL. Existing recordings can be viewed without rerunning a policy.

### Authorize a proposal provider

Only run the next command if you want to send the selected policy, public task description, development measurements and up to two prior rejected edits with feedback to your signed-in provider. This can use subscription or API quota. Keep confidential policies and private verification artifacts outside this workflow.

```sh
python3 harness/bin/rah experiment improve harness/runs/repair \
  --agent codex --iterations 5 --target 0.90 --max-trials 20 --agent-timeout 180
```

Use a current signed-in Codex CLI or substitute `--agent claude` for Claude Code. Alternatively, `--agent-command /absolute/path/to/proposer` starts a trusted executable without a shell. It receives a text prompt on stdin and must return the complete restricted Python source on stdout. Each call starts in an empty temporary directory. The built-in adapters request read-only Codex with shell tools disabled or Claude with tools disabled. The subprocess still uses the local account and environment. Only use trusted executables. This is a local development harness, not a security boundary for untrusted agents.

### Selection and audit

- RAH evaluates proposals through the restricted worker. The model receives no evaluator editing interface. The baseline is the first revision. Later policies replace it only if they retain every previously passing seed and add at least one new pass. Rerunning the command reconstructs this selection from history.
- Every proposal consumes one attempt. Invalid, duplicate and timed-out proposals skip simulation. Each scored revision consumes a complete batch. The limits above allow up to five proposals, 180 seconds per provider call and 20 additional public trials. Each trial has its own 30-second worker limit. With four seeds, 90% requires four passes.
- Progress goes to stderr. The JSON summary on stdout names the selected policy, stop reason, trial count and decisions. A successful command may exhaust the budget below target. Check `stop` and `passed`. The newest revision can be a rejected candidate.
- Each invocation saves `improve-*/summary.json` and per-attempt prompts, responses, diffs and diagnoses when available. Each recorded public trial saves `vNNNN/seed-N.json` with scene geometry and frames for the viewer. Keep these local. Run one writer per experiment.
- The loop measures development performance. Submit the selected snapshot separately for independent verification.

## Verify under operator control

The trusted operator supplies a separate, known-good reference policy and a **new private audit directory**. Use a separate account or machine inaccessible to the submitting agent. Keep the submission as restricted policy text. The local CLI cannot guarantee secrecy from anyone with access to the verifier filesystem or process. The reference policy is intentionally absent from this repository.

```sh
python3 harness/bin/rah bench verify mixed-width-v1 \
  --policy "$SUBMISSION" --reference "$PRIVATE_REFERENCE" \
  --audit-dir "$PRIVATE_AUDIT_DIR" --episodes 4
```

Set those variables to absolute paths before running. The verifier freezes the submitted source before sampling fresh seeds outside the public set. It preflights layouts and retains only scenes that the reference solves. It fills the entire set before running the submission. The audit records the reference fingerprint, candidate scenes, reference outcomes and private trial results. The public report contains aggregate counts and fingerprints. Keep the audit directory private.

Verification defaults to four trials and permits 1–32. The verifier stops without a score if it cannot fill the set within four times the episode count or the runtime changes during the evaluation. Reference screening biases the cases toward what the reference can solve. Separate verification calls sample different cases. They do not provide a paired comparison or a public leaderboard.

## Compare two policies on the same unseen scenes

After at least two revisions, run this on the verifier machine with the same pinned runtime.
Set the reference and audit paths as above, outside the experiment and inaccessible to the proposing agent.

```sh
python3 harness/bin/rah experiment verify "$experiment" \
  --reference "$PRIVATE_REFERENCE" --audit-dir "$PRIVATE_AUDIT_DIR" --episodes 20
python3 harness/bin/rah experiment report "$experiment" --markdown
```

The first revision is the baseline. RAH replays the public selection rule from
`improve` and freezes the chosen policy before sampling. A failed last edit cannot
displace an earlier winner. If no edit qualified, both slots use the baseline.
The verifier screens the full set first, then evaluates both policies on every
accepted layout. The default 20 pairs cost 40 scored trials plus reference
screening. The same 1–32 limit and reference bias described above apply.

Each gain is a baseline failure that the selected policy solved. Each loss is
a regression. The generalization gap is the selected policy's development rate
minus its held-out rate. JSON reports express rates and differences as fractions.
The Markdown table uses percentage points. Small samples can give noisy estimates.

Only the verifier audit contains private layouts and per-trial evidence.
The experiment stores one aggregate comparison per history length. Run
`experiment report` without `--markdown` for offline JSON. It returns
`heldOut: null` before verification or after another revision. Older experiments
can still be reported offline. If the pinned runtime changed, rerun their policy
snapshots in a new experiment before verifying. Keep a single writer and avoid
using verification results to tune subsequent proposals.

## Derive a tracker policy from a Pilot demonstration

Use matching checkouts and build Armature as above. Export a successful Panda **Single cube** or **Colour sorting** Pilot report from Studio. From the robotics-agent-skills root, choose a new output directory.

```sh
python3 harness/bin/rah derive ~/Downloads/pilot-sort.json --out harness/runs/from-pilot
python3 harness/bin/rah bench run mixed-width-v1 --policy harness/runs/from-pilot/policy.py
```

For a pipeline, use `rah derive - --out -` to read a report from stdin and return JSON with `source` and `skill`. The input limit is 8 MiB. Invalid demonstrations exit 2.

Armature rebuilds the preset, replays joint targets and checks the poses, contacts and final placement. This verifies the simulated trajectory. Operator identity, intervention history and timing are self-reported. Keep the original trace private. The generated directory contains the restricted Python draft and a skill summary with contact spans, measured parameters and hashes.

The compiler uses a fixed pick-and-place routine. It maps first successful lift order to forward or reverse goal traversal, subtracts the measured median jaw offset from each new part width and bounds horizontal carry speed to 120–200 mm/s. It uses a 120 mm travel height for unobstructed flat benches. Each pick reads a fresh tracker sample. The target comes from the public goal relation. Regrasps and drops are collapsed into one transfer per part. A failed hold stops the trial. The policy has no camera perception, obstacle planning or learned recovery behavior.

Test edits on the public layouts. Use the verification procedure above with a separate reference for fresh layouts. Public results alone cannot establish generalization.

## Repair on one layout and test shifted pickups

Use the matching Armature checkout with `benchmarks/shifted-blocks-v1.json`. The four development seeds repeat one three-block layout. Held-out trials shift each pickup 55–90 mm along negative X and vary Z by up to 15 mm. Block sizes, mass, friction and destination zones stay fixed. This measures transfer to shifted pickups in the same simulator.

```sh
export ARMATURE_HOME="$PWD/../ARMATURE"
experiment=harness/runs/shifted-$(date +%Y%m%d-%H%M%S)
python3 harness/bin/rah experiment init "$experiment" --task shifted-blocks-v1
python3 harness/bin/rah experiment run "$experiment" --policy "$ARMATURE_HOME/scripts/studio-starter.py"
python3 harness/bin/rah experiment diagnose "$experiment"
```

Use the development-only repair procedure above, or score a revised file with `experiment run`. Once the policy is chosen, the verifier operator runs the following commands with a separate trusted reference and a fresh private audit path.

```sh
python3 harness/bin/rah experiment verify "$experiment" --reference "$REFERENCE" --audit-dir "$AUDIT" --episodes 20
python3 harness/bin/rah experiment report "$experiment" --markdown
python3 harness/bin/rah experiment watch "$experiment"
```

Open **Outcomes** to see the layout change and paired scores. **Compare with baseline** replays public trials. Treat verification as a final measurement. Further repairs need a fresh independent evaluation.
