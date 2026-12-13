"""按有序状态执行，失败时立即终止本次试验并保留截至失败时的轨迹。"""
import json
import numpy as np
from .robot_model import HOME, ROOT
from .inverse_kinematics import solve
from .controller import Controller

CFG=json.loads((ROOT/'configs/task.json').read_text())


class Failure(Exception):
    pass


class Task:
    def __init__(self,r,mode='smooth',callback=None,trace=False):
        self.r=r
        self.c=Controller(r,mode,callback,trace)
        self.objects={r.m.body(n).id for n in ('red','blue') if n in [r.m.body(i).name for i in range(r.m.nbody)]}
        self.events=[]

    def monitor(self,state):
        # 在每个物理步检查接触。世界体仅有桌面参与碰撞。
        r=self.r
        m,d=r.m,r.d
        sides=set()
        for i,j in d.contact.geom:
            a,b=m.geom_bodyid[i],m.geom_bodyid[j]
            if self.obj in (a,b):
                other=b if a==self.obj else a
                if other in (r.hand,r.jaw):
                    sides.add(other)
                elif other!=0:
                    self.collision=True
            elif not (0 in (a,b) and (a in self.objects or b in self.objects)):
                self.collision=True
        self.both=len(sides)==2
        self.touch=bool(sides)
        dt=m.opt.timestep
        self.bilateral=self.bilateral+dt if self.both else 0.
        z=d.xpos[self.obj,2]
        self.high=max(z,self.high)
        if state in ('lift','carry','lower'):
            self.lost=0. if self.touch else self.lost+dt
            if self.lost>CFG['max_loss_s'] or (state=='carry' and z<self.z0+CFG['min_rise_m']):
                self.drop=True
                raise Failure('lost_contact' if not self.touch else 'lost_height')
        if state in ('verify_place','return'):
            self.stable=self.stable+dt if self.at_goal() and not self.touch else 0.
        if d.time-self.start>CFG['max_time_s']:
            raise Failure('timeout')
        if not np.isfinite(d.qpos).all():
            raise Failure('nonfinite')

    def at_goal(self):
        p=self.r.d.xpos[self.obj]
        v=self.r.d.joint(self.name+'_free').qvel
        return (np.linalg.norm(p[:2]-self.dest)<=CFG['radius_m'] and
                abs(p[2]-.020)<CFG['height_tol_m'] and
                np.linalg.norm(v[:3])<CFG['max_linear_m_s'] and
                np.linalg.norm(v[3:])<CFG['max_angular_rad_s'])

    def move(self,state,seconds,xyz=None,grip=None,home=False):
        self.stage=state
        q=HOME.copy() if home else self.c.ref.copy()
        if xyz is not None:
            q[:5],info=solve(self.c.kin,np.asarray(xyz),q)
            if not info['ok']:
                raise Failure('ik_failed')
        if grip is not None:
            q[-1]=grip
        self.c.move(state,q,seconds,self.monitor)
        self.events.append((self.name,state,round(self.r.d.time,3),self.r.d.xpos[self.obj].copy()))

    def run(self,name='red'):
        r,d,m=self.r,self.r.d,self.r.m
        self.name=name
        self.obj=m.body(name).id
        color=m.geom(name).rgba
        zone='red_zone' if color[0]>color[2] else 'blue_zone'
        self.dest=m.geom(zone).pos[:2].copy()
        self.start=d.time
        self.bilateral=self.lost=self.stable=self.high=0.
        self.collision=self.drop=grasp=lift=placed=False
        begin=len(self.c.errors)
        initial=d.xpos[self.obj].copy()
        self.z0=initial[2]
        reason=''
        try:
            self.move('ready',.25,home=True)
            # 仿真真值只读。每次重新定位，不能沿用上一物块的坐标。
            x,y,self.z0=d.xpos[self.obj].copy()
            h=CFG['hover_m']
            self.move('pregrasp',1.,[x,y,h])
            self.move('approach',.38,[x-.002,y,.052])
            self.move('descend',.4,[x,y,CFG['pick_m']])
            self.move('close',.55,grip=CFG['grip_rad'])
            self.move('verify_grasp',.2)
            grasp=self.bilateral>=.05
            if not grasp:
                raise Failure('no_bilateral_contact')
            self.move('lift',.65,[x,y,h])
            lift=d.xpos[self.obj,2]>=self.z0+CFG['min_rise_m'] and self.both
            if not lift:
                raise Failure('insufficient_lift')
            self.move('carry',1.15,[*self.dest,h])
            self.move('lower',.6,[*self.dest,CFG['release_m']])
            self.move('release',.55,grip=HOME[-1])
            self.move('retreat',.65,[*self.dest,h])
            self.move('verify_place',.4)
            placed=self.stable>=CFG['stable_s']
            if not placed:
                raise Failure('unstable_or_outside')
            self.move('return',1.,home=True)
            if not self.at_goal():
                placed=False
                raise Failure('displaced_after_release')
            if np.max(abs(d.qpos[r.q]-HOME))>.02:
                raise Failure('home_error')
        except Failure as e:
            reason=str(e)
        errors=np.array(self.c.errors[begin:])
        return dict(object=name,x=initial[0],y=initial[1],z=initial[2],goal_x=self.dest[0],goal_y=self.dest[1],
                    goal_z=.02,grasp=int(grasp),lift=int(lift),placed=int(placed),success=int(not reason),
                    duration_s=round(d.time-self.start,4),tcp_rmse_mm=np.sqrt(np.mean(errors**2)) if errors.size else None,
                    unexpected_collision=int(self.collision),drop=int(self.drop),peak_z_m=self.high,
                    final_distance_mm=1000*np.linalg.norm(d.xpos[self.obj,:2]-self.dest),
                    failed_stage=self.stage if reason else '',reason=reason)
