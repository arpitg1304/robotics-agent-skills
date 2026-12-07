# Verifiers

A verifier turns the end of a trial into an outcome. Pick the most independent one that can
measure every relation in the goal, and know how often it is wrong.

| Verifier | Independence | Typical errors | Good for |
| --- | --- | --- | --- |
| Simulator ground truth | Full, if the program cannot read it | Only as good as the simulation | Development, logic, sensor integration |
| Separate measurement (fixed camera with a scripted check, a tracker, a scale, a switch) | High | Detection misses, calibration drift, occlusion | Repeated hardware trials |
| Vision model judging the end frame | Medium: sensitive to prompt, angle, lighting | Plausible-looking false successes, inconsistency between calls | Relations that are hard to script ("upright", "inside the cup") |
| Person confirming | High, but slow and tiring | Fatigue, leading questions, seeing what they hope to see | Early hardware work, audits of other verifiers |
| The program's own belief | None | Whatever bug the program has | Never as a verdict; useful as a claim to compare |

## Measuring a verifier

Before trusting an automatic verifier on hardware, audit it: run it on 20 or more end states
that a person also judges (include near misses on purpose), and count:

- **False success:** the verifier says success, the person says failure. The expensive error.
- **False failure:** the verifier says failure, the person says success.
- **Unknown rate:** how often it cannot decide.

Record these with the verifier's version. Re-audit after changing lighting, the camera, the
prompt or the threshold.

## Vision-model verifiers

- Ask about one relation at a time, with the tolerance in the question.
- Give reference images of success and of near-miss failure.
- Ask for "yes", "no" or "cannot tell", and treat "cannot tell" as unknown.
- Use the same prompt, model and image settings for every trial in a comparison.
- Do not let the agent that wrote the program write the judging prompt after seeing results.

## Unknowns

Unknown is information: it says the verifier needs a better view, a second camera or a
person's check. Report unknowns alongside successes and failures, and resolve them with a
person when the count is small. Do not retry a trial to make an unknown go away; that biases the
results toward the outcomes the verifier can see.

## Keeping the program away from the verifier

- In simulation: the program sees devices; the evaluator's state stays on the developer's side.
  Never copy ground truth from a report into the program.
- On hardware: the verifier can share a camera with the program, but runs its own check on its
  own frame after the trial, with code the program does not call.
- Held-out trials are not visible during development, and their results do not feed back into
  changes (see `trial-evaluation`).
