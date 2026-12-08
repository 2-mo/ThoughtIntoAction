"""Remote-call settings: callers may only send prompt and duration."""
import json
import tempfile
import unittest
from pathlib import Path
from unittest import mock

from embodied.applications.console.core import policy_remote
from embodied.applications.console.transport import policy_remote as transport_remote


class ConfigTests(unittest.TestCase):
    def setUp(self):
        self.folder = tempfile.TemporaryDirectory()
        self.path = Path(self.folder.name) / "policy_remote.json"

    def tearDown(self):
        self.folder.cleanup()

    def test_defaults_apply_until_the_operator_saves(self):
        config = policy_remote.load_config(self.path)
        self.assertIsNone(config["model_id"])
        self.assertTrue(config["rtc"])
        self.assertEqual(config["chunk_steps"], 50)

    def test_saved_config_round_trips(self):
        policy_remote.save_config({"model_id": "towel_v2_local", "rtc": False,
                                   "reinfer_remaining": 20, "guidance": 12.5}, self.path)
        config = policy_remote.load_config(self.path)
        self.assertEqual(config["model_id"], "towel_v2_local")
        self.assertFalse(config["rtc"])
        self.assertEqual(config["reinfer_remaining"], 20)
        self.assertAlmostEqual(config["guidance"], 12.5)

    def test_out_of_range_values_are_refused(self):
        for payload in ({"chunk_steps": 0}, {"blend": 99}, {"guidance": 101},
                        {"reinfer_remaining": 60}, {"rtc": "yes"}, {"model_id": ""}):
            with self.assertRaises(policy_remote.RemoteError):
                policy_remote.save_config(payload, self.path)


class RequestTests(unittest.TestCase):
    def test_only_prompt_and_duration_are_read(self):
        fields = policy_remote.request_fields({
            "prompt": "  Fold the towel on the table.  ", "seconds": 30,
            "server": "ws://evil:1", "model_id": "other", "rtc": True,
        })
        self.assertEqual(fields, {"prompt": "Fold the towel on the table.", "seconds": 30})

    def test_defaults_and_limits(self):
        self.assertEqual(policy_remote.request_fields({"prompt": "x"})["seconds"], 60)
        for payload in ({"prompt": ""}, {"prompt": "x" * 501}, {"prompt": "x", "seconds": 0},
                        {"prompt": "x", "seconds": 301}, {"prompt": 5}):
            with self.assertRaises(policy_remote.RemoteError):
                policy_remote.request_fields(payload)


class ProgressTests(unittest.TestCase):
    def test_counts_runner_events(self):
        lines = [
            json.dumps({"event": "connected", "server": "ws://x"}),
            json.dumps({"event": "chunk", "index": 1, "latency_ms": 480.5}),
            json.dumps({"event": "chunk", "index": 2, "latency_ms": 512.0}),
            json.dumps({"event": "rejected", "tick": 9}),
            "Traceback (most recent call last):",
        ]
        result = policy_remote.progress(lines)
        self.assertEqual(result["chunks"], 2)
        self.assertEqual(result["rejected"], 1)
        self.assertEqual(result["last_chunk_latency_ms"], 512.0)


class KernelSnapshotTests(unittest.TestCase):
    """`kernel` is what the caller polls for live feedback, so every field matters."""

    def snapshot(self, status, pair=None):
        client = mock.Mock()
        client.return_value.status.return_value = status
        with mock.patch.object(transport_remote, "live_runs", return_value=[Path("/run")]), \
                mock.patch.object(transport_remote, "ControlClient", client), \
                mock.patch("embodied.applications.workstation.pair_state.active_pair",
                           return_value=pair):
            return transport_remote._kernel_snapshot()

    def test_single_arm_reports_velocity_and_gripper_width(self):
        result = self.snapshot({
            "runtime_id": "robot-1", "phase": "hold", "owner": {"source": "policy"},
            "q": [0.1] * 6, "dq": [0.2] * 6, "gripper_width": 0.03,
            "gripper_widths": None, "feedback_age_ms": 12.5,
        })
        self.assertEqual(result["q"], [0.1] * 6)
        self.assertEqual(result["dq"], [0.2] * 6)
        self.assertEqual(result["gripper_width"], 0.03)
        self.assertEqual(result["feedback_age_ms"], 12.5)
        self.assertEqual(result["owner"], "policy")
        self.assertFalse(result["pair"])

    def test_pair_uses_the_merged_two_kernel_view(self):
        merged = {"pair": True, "runtime_id": "robot-pair", "phase": "hold", "owner": None,
                  "q": [0.1] * 12, "dq": [0.0] * 12, "gripper_width": 0.02,
                  "gripper_widths": [0.02, 0.04], "feedback_age_ms": 3.0}
        with mock.patch("embodied.applications.console.transport.system.pair_snapshot",
                        return_value=(merged, {}, [])) as pair_snapshot:
            result = self.snapshot(merged, pair={"runs": {"left": "/l", "right": "/r"}})
        pair_snapshot.assert_called_once()
        self.assertTrue(result["pair"])
        self.assertEqual(len(result["q"]), 12)
        self.assertEqual(result["gripper_widths"], [0.02, 0.04])

    def test_no_kernel_reports_disconnected(self):
        with mock.patch.object(transport_remote, "live_runs", return_value=[]), \
                mock.patch("embodied.applications.workstation.pair_state.active_pair",
                           return_value=None):
            self.assertEqual(transport_remote._kernel_snapshot(), {"connected": False})


if __name__ == "__main__":
    unittest.main()
