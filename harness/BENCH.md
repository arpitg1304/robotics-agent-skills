# Armature Bench · Mixed-width sorting

Can one policy place every cube when the widths, starting positions and destinations change? The first challenge uses a simulated Panda, a noisy object tracker and the independent Studio placement evaluator. It runs headlessly on macOS or Linux with Python 3.10+ and Node.js 22+.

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

## Verify under operator control

The trusted operator supplies a separate, known-good reference policy and a **new private audit directory**. Use a separate account or machine inaccessible to the submitting agent. Keep the submission as restricted policy text. The local CLI cannot guarantee secrecy from anyone with access to the verifier filesystem or process. The reference policy is intentionally absent from this repository.

```sh
python3 harness/bin/rah bench verify mixed-width-v1 \
  --policy "$SUBMISSION" --reference "$PRIVATE_REFERENCE" \
  --audit-dir "$PRIVATE_AUDIT_DIR" --episodes 4
```

Set those variables to absolute paths before running. The verifier freezes the submitted source before sampling fresh seeds outside the public set. It preflights layouts and retains only scenes that the reference solves. It fills the entire set before running the submission. The audit records the reference fingerprint, candidate scenes, reference outcomes and private trial results. The public report contains aggregate counts and fingerprints. Keep the audit directory private.

Verification defaults to four trials and permits 1–32. The verifier stops without a score if it cannot fill the set within four times the episode count or the runtime changes during the evaluation. Reference screening biases the cases toward what the reference can solve. Separate verification calls sample different cases. They do not provide a paired comparison or a public leaderboard.
