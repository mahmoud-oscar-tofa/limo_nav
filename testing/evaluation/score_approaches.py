"""Score paired short-range visible-object approach trials from a run sheet."""

import argparse
import csv
import json
import math
from collections import defaultdict
from itertools import combinations
from pathlib import Path

from compute_metrics import all_known_true, flag, measurements, number, rates, rows

FIELDS = (
    "pair_id config expected_object first_object elapsed_s time_limit_s collision "
    "takeover interventions travelled_m end_reason"
).split()


def nonnegative(row, key):
    value = number(row[key])
    if value is not None and value < 0:
        raise ValueError("{}: {} must be nonnegative".format(row["pair_id"], key))
    return value


def score(row):
    pair_id = row["pair_id"]
    limit = number(row["time_limit_s"])
    if limit is None or limit <= 0 or not row["expected_object"] or row["expected_object"] == "NONE":
        raise ValueError("{}: supply a positive time_limit_s and an expected object ID".format(pair_id))
    elapsed = nonnegative(row, "elapsed_s")
    travelled = nonnegative(row, "travelled_m")
    count = int(row["interventions"]) if row["interventions"] else None
    if count is not None and count < 0:
        raise ValueError("{}: negative intervention count".format(pair_id))
    collision, takeover = flag(row, "collision"), flag(row, "takeover")
    reason = row["end_reason"]
    if reason not in ("stop", "wrong_stop", "timeout", "takeover", "collision", ""):
        raise ValueError("{}: invalid end_reason".format(pair_id))
    if (reason == "collision" and collision is False) or (reason == "takeover" and takeover is False):
        raise ValueError("{}: end_reason contradicts observed flags".format(pair_id))
    if reason == "collision":
        collision = True
    if reason == "takeover":
        takeover = True
    selected = row["first_object"] == row["expected_object"] if row["first_object"] else None
    success = all_known_true([
        selected, reason == "stop" if reason else None, elapsed <= limit if elapsed is not None else None,
        None if collision is None else not collision, None if takeover is None else not takeover,
    ])
    return dict(pair_id=pair_id, config=row["config"], target_selection=selected,
                navigation_success=success, collision=collision,
                interventions=count, travelled_m=travelled)


def comparison(left, right, configs):
    first, second = configs[left], configs[right]
    common = sorted(first.keys() & second.keys())
    outcomes = [(first[k]["navigation_success"], second[k]["navigation_success"]) for k in common]
    observed = [(a, b) for a, b in outcomes if a is not None and b is not None]
    left_wins = sum(a and not b for a, b in observed)
    right_wins = sum(b and not a for a, b in observed)
    discordant = left_wins + right_wins
    tail = sum(math.comb(discordant, i) for i in range(min(left_wins, right_wins) + 1))
    p = min(1.0, 2 * tail / (2 ** discordant)) if observed else None
    return dict(left=left, right=right, shared_pairs=len(common), both_observed=len(observed),
                left_only_success=left_wins, right_only_success=right_wins, mcnemar_exact_p=p)


def report(path):
    configs = defaultdict(dict)
    conditions = {}
    for row in rows(path, FIELDS):
        pair, config = row["pair_id"], row["config"]
        if not pair or not config or pair in configs[config]:
            raise ValueError("supply a unique, nonempty pair_id/config combination")
        result = score(row)
        condition = (row["expected_object"], float(row["time_limit_s"]))
        if conditions.setdefault(pair, condition) != condition:
            raise ValueError("{}: expected object and time limit differ across configurations".format(pair))
        configs[config][pair] = result
    if not configs:
        raise ValueError("sheet contains no trials")
    summaries = {}
    for config, trials in configs.items():
        runs = list(trials.values())
        covered = [r for r in runs if r["interventions"] is not None and r["travelled_m"] is not None]
        metres = sum(r["travelled_m"] for r in covered)
        interventions = sum(r["interventions"] for r in covered)
        summaries[config] = dict(
            trials=len(runs), target_selection=rates([r["target_selection"] for r in runs]),
            navigation_success=rates([r["navigation_success"] for r in runs]),
            collision_rate=rates([r["collision"] for r in runs]),
            safety_intervention_rate=rates([None if r["interventions"] is None else r["interventions"] > 0
                                            for r in runs]),
            interventions_per_trial=measurements([r["interventions"] for r in runs]),
            interventions_per_metre=dict(observed=len(covered), total_interventions=interventions,
                                        total_metres=metres, rate=interventions/metres if metres else None),
        )
    return dict(runs=[r for trials in configs.values() for r in trials.values()], by_config=summaries,
                paired_comparisons=[comparison(a, b, configs) for a, b in combinations(sorted(configs), 2)])


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("sheet", type=Path)
    try:
        print(json.dumps(report(parser.parse_args().sheet), indent=2, allow_nan=False))
    except (ValueError, OSError, csv.Error) as exc:
        parser.exit(2, "Evaluation error: {}\n".format(exc))
