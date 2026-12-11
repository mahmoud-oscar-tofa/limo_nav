"""Convert single-trajectory ROS 2 MCAPs to supervised LeLaN velocity windows offline."""

import argparse
from bisect import bisect_right
import csv
import hashlib
from io import BytesIO
import json
import math
from pathlib import Path
import re

# The released LeLaN loss integrates each of its 24 velocity pairs for 0.333 s.
HORIZON = 24
PERIOD_NS = 333_000_000


def file_hash(path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def read_index(path):
    with path.open(newline="", encoding="utf-8-sig") as src:
        reader = csv.DictReader(src)
        if reader.fieldnames != ["trajectory_id", "group_id", "bag", "instruction"]:
            raise ValueError("expected trajectory_id,group_id,bag,instruction")
        rows = list(reader)
    ids, digests = set(), set()
    for row in rows:
        trajectory = row["trajectory_id"]
        if not re.fullmatch(r"[a-zA-Z0-9][a-zA-Z0-9_.-]*", trajectory or "") or trajectory in ids:
            raise ValueError("invalid or duplicate trajectory ID")
        if None in row or not all(v and v.strip() for v in row.values()):
            raise ValueError("missing index field or extra CSV column")
        if not re.fullmatch(r"[a-zA-Z0-9][a-zA-Z0-9_.-]*", row["group_id"]):
            raise ValueError("use a canonical group ID without whitespace")
        bag = path.parent / row["bag"]
        digest = file_hash(bag)
        if digest in digests:
            raise ValueError("same recording listed twice")
        ids.add(trajectory)
        digests.add(digest)
        row.update(bag=bag, bag_sha256=digest)
    return rows


def group_split(groups, seed):
    groups = sorted(set(groups), key=lambda g: hashlib.sha256((str(seed) + "\0" + g).encode()).digest())
    if len(groups) < 3:
        raise ValueError("at least three independent groups required for train/validation/test")
    holdout = max(1, round(0.15 * len(groups)))
    return {group: ("test" if i < holdout else "validation" if i < 2 * holdout else "train")
            for i, group in enumerate(groups)}


def read_messages(bag, topics, instruction):
    from mcap.reader import make_reader
    from mcap_ros2.decoder import DecoderFactory
    from PIL import Image

    names = dict(zip(topics, ["sensor_msgs/msg/CompressedImage", "geometry_msgs/msg/Twist", "std_msgs/msg/String"]))
    frames, stamps, actions = [], [], []
    prompt_start = None
    with bag.open("rb") as stream:
        reader = make_reader(stream, decoder_factories=[DecoderFactory()], validate_crcs=True)
        for schema, channel, record, msg in reader.iter_decoded_messages(topics=topics):
            kind = names[channel.topic]
            if schema is None or schema.name.replace("/msg/", "/") != kind.replace("/msg/", "/"):
                raise ValueError("wrong ROS type on " + channel.topic)
            ns = record.log_time
            if channel.topic == topics[2]:
                if msg.data.strip() != instruction.strip():
                    raise ValueError("recorded instruction differs from trajectory index")
                if prompt_start is None:
                    prompt_start = ns
            elif channel.topic == topics[1]:
                pair = [msg.linear.x, msg.angular.z]
                if not all(math.isfinite(v) for v in pair) or any(
                    v != 0 for v in (msg.linear.y, msg.linear.z, msg.angular.x, msg.angular.y)
                ):
                    raise ValueError("invalid planar velocity in " + bag.name)
                if stamps and ns <= stamps[-1]:
                    raise ValueError("ambiguous action timestamps")
                stamps.append(ns)
                actions.append(pair)
            else:
                payload = bytes(msg.data)
                with Image.open(BytesIO(payload)) as image:
                    if image.format != "JPEG" or image.mode != "RGB":
                        raise ValueError("expected a JPEG color observation")
                    image.load()
                if frames and ns <= frames[-1][0]:
                    raise ValueError("ambiguous camera timestamps")
                frames.append((ns, payload))
    if not frames or not actions or prompt_start is None:
        raise ValueError("trajectory missing RGB, actions or confirmed instruction")
    return frames, stamps, actions, prompt_start


def convert(row, directory, topics, age_ns):
    frames, stamps, actions, start = read_messages(row["bag"], topics, row["instruction"])
    directory.mkdir()
    used_hashes = set()
    windows = []
    for ns, payload in frames:
        end = ns + (HORIZON - 1) * PERIOD_NS
        if ns < start or end > stamps[-1]:
            continue
        targets = []
        for step in range(HORIZON):
            t = ns + step * PERIOD_NS
            idx = bisect_right(stamps, t) - 1
            if idx < 0 or t - stamps[idx] > age_ns:
                break
            targets.append(actions[idx])
        if len(targets) != HORIZON:
            continue
        filename = str(ns) + ".jpg"
        digest = hashlib.sha256(payload).hexdigest()
        used_hashes.add(digest)
        (directory / filename).write_bytes(payload)
        windows.append(dict(frame=filename, frame_sha256=digest, stamp_ns=ns, actions=targets))
    if not windows:
        raise ValueError(row["trajectory_id"] + ": no complete, fresh 24-action windows")
    (directory / "windows.json").write_text(json.dumps(windows) + "\n")
    return len(windows), len(frames), used_hashes


def prepare(index, out, topics, max_age_ms, seed, provenance):
    if not math.isfinite(max_age_ms) or max_age_ms <= 0 or len(set(topics)) != 3:
        raise ValueError("require a positive finite max age and three distinct topics")
    rows = read_index(index)
    splits = group_split((r["group_id"] for r in rows), seed)
    out.mkdir(parents=True, exist_ok=False)
    trajectories, owners = [], {}
    for row in rows:
        split = splits[row["group_id"]]
        count, total, hashes = convert(row, out / row["trajectory_id"], topics, int(max_age_ms * 1e6))
        for digest in hashes:
            if owners.setdefault(digest, split) != split:
                raise ValueError("identical RGB payload appears across splits")
        record = {k: row[k] for k in ("trajectory_id", "group_id", "bag_sha256", "instruction")}
        trajectories.append(dict(**record, split=split, frames=total, windows=count,
                                 windows_sha256=file_hash(out / row["trajectory_id"] / "windows.json")))
    result = dict(format_version=1, provenance=provenance, horizon=HORIZON, period_ns=PERIOD_NS,
                  clock="MCAP recorder log_time ns", topics=topics, max_action_age_ms=max_age_ms,
                  seed=seed, index_sha256=file_hash(index), trajectories=trajectories)
    # Write the completion marker only after validating all trajectories. Failed directories
    # keep their evidence and cannot be accidentally reused by another conversion.
    with (out / "manifest.json").open("x") as stream:
        json.dump(result, stream, indent=2)
        stream.write("\n")
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("index", type=Path)
    parser.add_argument("out", type=Path)
    parser.add_argument("--rgb-topic", required=True)
    parser.add_argument("--action-topic", required=True)
    parser.add_argument("--instruction-topic", required=True)
    parser.add_argument("--max-action-age-ms", type=float, required=True)
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--provenance", choices=("physical", "simulation", "synthetic"), required=True)
    args = parser.parse_args()
    try:
        prepare(args.index, args.out, [args.rgb_topic, args.action_topic, args.instruction_topic],
                args.max_action_age_ms, args.seed, args.provenance)
    except (ValueError, OSError, ImportError) as error:
        parser.exit(2, f"Conversion failed: {error}\n")
