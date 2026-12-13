import numpy as np
import mujoco as mj

# 固定指尖内表面约 x=-7 mm。为 32 mm 方块留出接近间隙。
TCP = np.array([.010, -.0002, -.086])


def pose(r,d):
    R = d.xmat[r.hand].reshape(3,3)
    return d.xpos[r.hand]+R@TCP, R.copy()


class Kinematics:
    """使用独立 MjData 做假想姿态计算，绝不覆盖动力学现场。"""
    def __init__(self,r):
        self.r, self.d = r, mj.MjData(r.m)

    def fk(self,q):
        r,d = self.r,self.d
        d.qpos[r.q[:5]]=q[:5]
        mj.mj_kinematics(r.m,d)
        mj.mj_comPos(r.m,d)
        return pose(r,d)

    def jac(self):
        r,d = self.r,self.d
        jp,jr = np.empty((2,3,r.m.nv))
        mj.mj_jac(r.m,d,jp,jr,pose(r,d)[0],r.hand)
        return jp[:,r.v[:5]],jr[:,r.v[:5]]
