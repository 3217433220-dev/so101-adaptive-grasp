"""Bounded pitch relaxation for approach waypoints in the SO-101 simulation."""

import numpy as np

from src.grasp_fsm import Failure, Task
from src.inverse_kinematics import solve


class AdaptiveTask(Task):
    """Keep the vertical path whenever possible. Never retry a physical action."""

    def run(self, name="red"):
        self.adjustments = {}
        return super().run(name)

    def move(self, state, seconds, xyz=None, grip=None, home=False):
        # The baseline raises ik_failed before starting a physical motion.
        try:
            return super().move(state, seconds, xyz, grip, home)
        except Failure as error:
            if str(error) != "ik_failed" or state not in {"pregrasp", "approach", "lift"}:
                raise

        # Start each candidate at the last commanded pose, not a failed iterate.
        # At contact and release we still require the original vertical solution.
        for degrees in (88, 86, 84, 82, 80):
            goal = self.c.ref.copy()
            joints, info = solve(self.c.kin, np.asarray(xyz), goal, pitch=np.deg2rad(degrees))
            if not info["ok"]:
                continue
            goal[:5] = joints
            self.adjustments[state] = degrees
            self.c.move(state, goal, seconds, self.monitor)
            self.events.append((self.name, state, round(self.r.d.time, 3), self.r.d.xpos[self.obj].copy()))
            return
        raise Failure("ik_failed")
