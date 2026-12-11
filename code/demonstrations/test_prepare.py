"""Small synthetic CDR bags exercise conversion. They are never physical demonstrations."""
import csv
from io import BytesIO
import json
from pathlib import Path
import tempfile
import unittest

from prepare import group_split, prepare, PERIOD_NS, HORIZON
try:
    from mcap_ros2.writer import Writer
    from PIL import Image
except ImportError:
    Writer = None

TOPICS = ("/rgb", "/action", "/instruction")
IMAGE = """std_msgs/Header header
string format
uint8[] data
================================================================================
MSG: std_msgs/Header
builtin_interfaces/Time stamp
string frame_id
================================================================================
MSG: builtin_interfaces/Time
int32 sec
uint32 nanosec"""
TWIST = """geometry_msgs/Vector3 linear
geometry_msgs/Vector3 angular
================================================================================
MSG: geometry_msgs/Vector3
float64 x
float64 y
float64 z"""


def write_fixture(path, color, prompt, last_step=24):
    jpeg = BytesIO()
    Image.new("RGB", (4, 4), color).save(jpeg, format="JPEG")
    t0 = 1_000_000_000
    with path.open("wb") as stream:
        writer = Writer(stream)
        text = writer.register_msgdef("std_msgs/msg/String", "string data")
        twist = writer.register_msgdef("geometry_msgs/msg/Twist", TWIST)
        image = writer.register_msgdef("sensor_msgs/msg/CompressedImage", IMAGE)
        writer.write_message(TOPICS[2], text, {"data": prompt}, log_time=t0)
        for i in range(last_step):
            t = t0 + PERIOD_NS * i
            writer.write_message(TOPICS[1], twist, {"linear": {"x": i / 100.0}, "angular": {"z": -0.1}}, log_time=t)
            writer.write_message(TOPICS[0], image, {"data": jpeg.getvalue(), "format": "jpeg"}, log_time=t)
        writer.finish()


@unittest.skipUnless(Writer, "requires mcap-ros2-support and Pillow")
class PreparationTests(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.root = Path(temporary.name)
        self.index = self.root / "index.csv"
        self.output = self.root / "dataset"
        with self.index.open("w", newline="") as stream:
            writer = csv.writer(stream)
            writer.writerow(("trajectory_id", "group_id", "bag", "instruction"))
            for i, color in enumerate(("red", "green", "blue", "white")):
                bag = self.root / (str(i) + ".mcap")
                write_fixture(bag, color, "Approach the cup.")
                writer.writerow((f"traj{i}", f"group{i % 3}", bag.name, "Approach the cup."))

    def convert(self):
        return prepare(self.index, self.output, TOPICS, 100, 42, "synthetic")

    def test_alignment_and_trajectory_integrity(self):
        record = self.convert()
        self.assertEqual(len(record["trajectories"]), 4)
        self.assertEqual(record["provenance"], "synthetic")
        rows = record["trajectories"]
        self.assertEqual(rows[0]["split"], rows[3]["split"])
        self.assertEqual({r["split"] for r in rows}, {"train", "validation", "test"})
        windows = json.loads((self.output / "traj0/windows.json").read_text())
        self.assertEqual(len(windows), 1)
        self.assertEqual(len(windows[0]["actions"]), HORIZON)
        self.assertEqual(windows[0]["actions"][-1], [0.23, -0.1])
        with self.assertRaises(FileExistsError):
            self.convert()

    def test_no_padding_after_short_recording(self):
        write_fixture(self.root / "0.mcap", "red", "Approach the cup.", 22)
        with self.assertRaisesRegex(ValueError, "no complete"):
            self.convert()
        self.assertFalse((self.output / "manifest.json").exists())

    def test_refuse_mismatched_instruction(self):
        write_fixture(self.root / "0.mcap", "red", "Approach the bottle.")
        with self.assertRaisesRegex(ValueError, "instruction differs"):
            self.convert()

    def test_reject_duplicate_recording(self):
        (self.root / "0.mcap").write_bytes((self.root / "1.mcap").read_bytes())
        with self.assertRaisesRegex(ValueError, "recording listed twice"):
            self.convert()

    def test_reject_duplicate_observation_across_splits(self):
        write_fixture(self.root / "0.mcap", "blue", "  Approach the cup.")
        with self.assertRaisesRegex(ValueError, "RGB payload appears across splits"):
            self.convert()

    def test_group_whitespace_cannot_split_a_layout(self):
        self.index.write_text(self.index.read_text().replace("group0", "group0 ", 1))
        with self.assertRaisesRegex(ValueError, "canonical group"):
            self.convert()

    def test_reject_checkpoint_scored_on_changed_split(self):
        from evaluate_actions import check_training_record
        record = self.root / "training.json"
        record.write_text(json.dumps(dict(manifest_sha256="v1", checkpoint_sha256="ck",
                                          provenance="synthetic")))
        check_training_record(record, "v1", "ck", "synthetic")
        with self.assertRaisesRegex(ValueError, "training record"):
            check_training_record(record, "different_split", "ck", "synthetic")

    def test_group_assignment_is_independent_of_row_order(self):
        self.assertEqual(group_split(list("abcdef"), 4), group_split(list("fedcba"), 4))
        with self.assertRaises(ValueError):
            group_split(["g", "g"], 42)
