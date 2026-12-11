import importlib.util
import math
import subprocess
from unittest.mock import patch
from pathlib import Path
from types import SimpleNamespace
import unittest

SCRIPTS = Path(__file__).resolve().parents[2] / "PROJECT_RECOVERY" / "scripts"


def load_script(name):
    spec = importlib.util.spec_from_file_location(name, SCRIPTS / (name + ".py"))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


health = load_script("sensor_health")
graph = load_script("verify_robot_interfaces")


def row(role, t, **changes):
    values = dict(role=role, receipt_ns=t, ros_now_ns=t+10, stamp_ns=t, frame_id="test", payload_ok=True)
    return dict(values, **changes)


class HealthTests(unittest.TestCase):
    def test_interleaved_rate_and_nearest_skew(self):
        rows = [row("rgb", 100000000), row("scan", 110000000),
                row("scan", 200000000), row("rgb", 220000000), row("rgb", 225000000)]
        result = health.summarize(rows, ["rgb","scan"], .5, .5, 0, 300000000)
        self.assertTrue(result["passed"])
        self.assertEqual(result["streams"]["rgb"]["mean_received_hz"], 16)
        self.assertEqual(result["rgb_to_nearest_scan_skew_ms"], {"pairs": 3, "median": 20, "max": 25})

    def test_missing_stale_regressing_and_trailing_gap(self):
        rows = [row("scan", 100, ros_now_ns=900000100), row("scan", 200, stamp_ns=90, payload_ok=False)]
        result = health.summarize(rows, ["rgb","scan"], .5, .5, 0, 2000000000)
        self.assertFalse(result["passed"])
        self.assertIsNone(result["streams"]["rgb"]["mean_received_hz"])
        scan = result["streams"]["scan"]
        self.assertEqual((scan["invalid_payload"], scan["nonincreasing_stamp"], scan["stale"]), (1,1,1))
        self.assertGreater(scan["max_gap_s_including_window_edges"], 1.99)

    def test_laser_requires_return_in_verified_front(self):
        ns = SimpleNamespace
        scan = ns(header=ns(stamp=ns(sec=1,nanosec=0), frame_id="laser"),
                  angle_min=-1., angle_max=1., angle_increment=1.,
                  range_min=.05, range_max=8., ranges=[.5, math.inf, math.nan])
        first = health.sample("scan", scan, 0, 0, 0, .1)
        self.assertEqual(first["positive_infinity"], 1)
        self.assertFalse(first["payload_ok"])
        self.assertTrue(health.sample("scan", scan, 0, 0, -1., .1)["payload_ok"])

    def test_image_truncation(self):
        ns = SimpleNamespace
        img = ns(header=ns(stamp=ns(sec=1,nanosec=0), frame_id="cam"),
                 height=2, width=2, step=6, encoding="bgr8", data=bytes(11))
        self.assertFalse(health.sample("rgb",img,0,0,0,1)["payload_ok"])

    def test_imu_covariance_sentinel_and_nonfinite_odometry(self):
        ns = SimpleNamespace
        header = ns(stamp=ns(sec=1,nanosec=1), frame_id="body")
        vec = ns(x=0., y=0., z=0., w=1.)
        imu = ns(header=header, angular_velocity=vec, linear_acceleration=vec, orientation=vec,
                 angular_velocity_covariance=[0], linear_acceleration_covariance=[-1],
                 orientation_covariance=[-1])
        self.assertTrue(health.sample("imu", imu, 0, 0, 0, 1)["payload_ok"])
        imu.angular_velocity_covariance = [-1]
        self.assertFalse(health.sample("imu", imu, 0, 0, 0, 1)["payload_ok"])
        odom = ns(header=header, child_frame_id="base", pose=ns(pose=ns(position=vec, orientation=vec)),
                  twist=ns(twist=ns(linear=vec, angular=vec)))
        self.assertTrue(health.sample("odometry", odom, 0, 0, 0, 1)["payload_ok"])
        vec.x = math.inf
        self.assertFalse(health.sample("odometry", odom, 0, 0, 0, 1)["payload_ok"])

    def test_nvpmodel_partial_query_cannot_look_fully_observed(self):
        import preflight
        result = subprocess.CompletedProcess([], 0, stdout="NV Power Mode: 15W\n0",
                                             stderr="NVPM ERROR: failed to read PARAM EMC")
        with patch.object(preflight.subprocess, "run", return_value=result):
            self.assertEqual(preflight.power_mode()["status"], "partial")

    def test_graph_discovery_does_not_infer_endpoint_from_name(self):
        report = {"topics":{"/found":{"types":["x"],"publishers":[]}}}
        mapping = {"a":{"topic":None,"type":"x"}, "b":{"topic":"/found","type":"x"},
                   "c":{"topic":"/other","type":"x"}, "d":{"topic":"/found","type":"z"}}
        statuses = [v["status"] for v in graph.role_checks(report, mapping).values()]
        self.assertEqual(statuses, ["unconfigured","no_publisher","missing_topic","type_mismatch"])


if __name__ == "__main__":
    unittest.main()
