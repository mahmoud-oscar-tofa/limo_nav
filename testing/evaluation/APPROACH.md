# Visible-object approach study

This protocol scores the proposal's text-guided approach in a controlled course. It implements the paired design proposed in [decision D9](../../docs/edge_decisions.md). Agree the 0.3 m success radius and time budget before testing.

1. Copy `approach_trials.csv` into the session folder. Give each setup a `pair_id` and record its start pose, text instruction, named object's unique ID and layout (including a distractor) in the session notes. Run the same setup under each configuration, for example pretrained, fine-tuned, and fine-tuned FP16. Interleave configuration order. D9 proposes at least 30 paired setups per configuration. Give repeated setups distinct repeat IDs.
2. Enter each attempted run, including failures. Start the clock when the instruction is issued. Record the **first** object within 0.3 m of the robot, using the same tape-measured reference points every time. Use the exact object ID, `NONE` for a verified run with no object in range, or an empty cell when evidence is missing. In the case of simultaneous entries, record uncertainty in the session notes and leave the first object blank.
3. End the trial on the first stop within the radius of an object, the time limit, physical contact or operator takeover. Record `end_reason` as `stop` (target stop), `wrong_stop` (other object), `timeout`, `collision` or `takeover`, elapsed seconds and the agreed positive time limit in seconds. Use collision and takeover flags of 1/0 for observed yes/no. Record collision on any contact. A safety intervention is a distinct LiDAR override episode. Record the count and cumulative distance driven in metres using reliable odometry. Leave unknown values empty. A complete log with no overrides yields a count of zero.
4. From the repository root, run the synthetic example. For robot data, substitute the filled sheet.

```sh
python3 testing/evaluation/score_approaches.py testing/evaluation/examples/approach_trials.csv
```

**Scoring.** Target selection is correct when the first object approached matches the instruction. Navigation success requires correct selection, the target stop within the time budget, and no collision or takeover. If the robot approaches the target then stops at a different object, use `wrong_stop`. Each configuration reports selection and navigation success, physical collision rate, mean interventions per trial, and interventions per metre (sum of episodes divided by sum of travelled metres for trials with both measurements). The zero-distance denominator produces a missing value.

Wilson 95% intervals accompany binary outcomes. Each configuration pair also reports matching observed trials, the counts where one succeeded and the other failed, and the exact two-sided McNemar p-value. Report the counts and missing observations with these statistics. The example rows are fabricated inputs for testing.

The binary safety-intervention rate is the fraction of trials with a known episode count that experienced at least one LiDAR override. Missing coverage remains unknown. Episode counts per trial and per metre quantify frequency within a run.
