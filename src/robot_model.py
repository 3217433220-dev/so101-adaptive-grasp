"""由编译后的模型建立映射，统一按机械链顺序读写。"""
from pathlib import Path
import csv
import numpy as np
import mujoco as mj

ROOT = Path(__file__).resolve().parents[1]
MODEL = ROOT/'assets/robotstudio_so101'
NAMES = 'shoulder_pan shoulder_lift elbow_flex wrist_flex wrist_roll gripper'.split()
HOME = np.array([0., -.65, .76, 1.15, .05, .8])


def save(path, rows):
    with open(ROOT/path, 'w', newline='', encoding='utf-8') as f:
        w = csv.DictWriter(f, fieldnames=rows[0])
        w.writeheader()
        w.writerows(rows)


class Robot:
    def __init__(self, model=None):
        m = self.m = model or mj.MjModel.from_xml_path(str(MODEL/'scene.xml'))
        self.d = mj.MjData(m)
        self.j = j = np.array([m.joint(n).id for n in NAMES])
        self.q, self.v = m.jnt_qposadr[j], m.jnt_dofadr[j]
        self.u = u = np.array([np.flatnonzero(m.actuator_trnid[:, 0] == i).item() for i in j])
        assert np.all(m.jnt_type[j] == mj.mjtJoint.mjJNT_HINGE)
        assert np.all(m.actuator_trntype[u] == mj.mjtTrn.mjTRN_JOINT)
        assert np.allclose(m.actuator_gear[u, 0], 1)
        assert np.allclose(m.actuator_gainprm[u, 0], -m.actuator_biasprm[u, 1])
        self.lo = np.maximum(m.jnt_range[j, 0], m.actuator_ctrlrange[u, 0])
        self.hi = np.minimum(m.jnt_range[j, 1], m.actuator_ctrlrange[u, 1])
        self.hand = m.body('gripper').id
        self.jaw = m.jnt_bodyid[j[-1]]
        self.reset()

    def reset(self, q=HOME):
        mj.mj_resetData(self.m, self.d)
        self.d.qpos[self.q] = self.d.ctrl[self.u] = q
        mj.mj_forward(self.m, self.d)

    def mapping(self):
        m = self.m
        return [dict(joint=n, role='jaw' if k==5 else 'arm', qpos=self.q[k],
                     qvel=self.v[k], actuator=m.actuator(i).name, id=i,
                     lower_rad=self.lo[k], upper_rad=self.hi[k],
                     kp=m.actuator_gainprm[i,0], kv=-m.actuator_biasprm[i,2],
                     limit_Nm=m.actuator_forcerange[i,1]) for k,(n,i) in enumerate(zip(NAMES,self.u))]
