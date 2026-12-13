import unittest
from unittest.mock import patch

from adaptive.benchmark import pair
from adaptive.task import AdaptiveTask
from src.grasp_fsm import CFG
from src.simulation import scene


class AdaptiveTests(unittest.TestCase):
    def test_recover_edge_target(self):
        fixed, adaptive = pair(("edge", 410000))
        self.assertEqual((fixed["failed_stage"], fixed["reason"]), ("pregrasp", "ik_failed"))
        self.assertEqual(adaptive["pregrasp_deg"], 88)
        self.assertEqual(adaptive["success"], 1)
        self.assertFalse(adaptive["unexpected_collision"] or adaptive["drop"])

    def test_no_change_on_reachable_target(self):
        fixed, adaptive = pair(("base", 420000))
        fixed.pop("policy")
        adaptive.pop("policy")
        self.assertEqual(fixed, adaptive)

    def test_unreachable_target_is_rejected(self):
        task = AdaptiveTask(scene(.40, 0))
        result = task.run()
        self.assertEqual(result["reason"], "ik_failed")
        self.assertEqual([event[1] for event in task.events], ["ready"])

    def test_does_not_retry_timeouts(self):
        with patch.dict(CFG, max_time_s=.3):
            result = AdaptiveTask(scene()).run()
        self.assertEqual(result["reason"], "timeout")
        self.assertEqual(result["failed_stage"], "pregrasp")
