import numpy as np
import mujoco as mj
from .kinematics import Kinematics, pose
from .trajectory import segment
from .robot_model import HOME

DECIMATION = 2


class Controller:
    def __init__(self,r,mode='smooth',callback=None,trace=False):
        self.r,self.mode,self.callback,self.trace = r,mode,callback,trace
        self.dt = DECIMATION*r.m.opt.timestep
        self.kin = Kinematics(r)
        self.ref = HOME.copy()
        self.logs,self.errors = [],[]

    def move(self,state,goal,duration,monitor=None):
        r=self.r
        d,m=r.d,r.m
        for ref in segment(self.ref,goal,round(duration/self.dt),self.mode):
            # 位置伺服器输入为弧度，输出从最后物理子步读取。
            d.ctrl[r.u]=np.clip(ref,r.lo,r.hi)
            for _ in range(DECIMATION):
                mj.mj_step(m,d)
                if monitor:
                    monitor(state)
            mj.mj_kinematics(m,d)
            actual=pose(r,d)[0]
            target=self.kin.fk(ref)[0]
            self.errors.append(1000*np.linalg.norm(target-actual))
            if self.trace:
                row=dict(t_s=d.time,state=state,error_mm=self.errors[-1])
                for key,vec in [('p',actual),('target',target),('ref',ref),('q',d.qpos[r.q]),
                                ('u',d.ctrl[r.u]),('v',d.qvel[r.v]),('tau',d.qfrc_actuator[r.v])]:
                    row.update({key+str(i):v for i,v in enumerate(vec)})
                self.logs.append(row)
            if self.callback:
                self.callback(r,state)
        self.ref=goal.copy()
