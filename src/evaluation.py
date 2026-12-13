"""每个组内样本由独立种子生成。B/C/E 共用一组坐标，组间对比采用配对设计。"""
import csv
import hashlib
import json
from .robot_model import ROOT, HOME, Robot, save, np
from .grasp_fsm import Task
from .simulation import scene
from .kinematics import Kinematics
from .inverse_kinematics import solve

PLAN=json.loads((ROOT/'configs/experiment.json').read_text())


def lock():
    paths=[p for pattern in ('src/*.py','configs/*.json','experiments/*.py','assets/**/*.xml','assets/**/*.stl')
           for p in ROOT.glob(pattern)]
    return {p.relative_to(ROOT).as_posix():hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(paths)}


def sample(seed,region):
    a,b,c,d=PLAN[region]
    return np.random.default_rng(seed).uniform([a,c],[b,d])


def cases(dev):
    seed=PLAN['dev_seed' if dev else 'test_seed']
    for i in range(16 if dev else PLAN['base_n']):
        yield 'A','base',seed+i,'base',.03,1.,'smooth'
    for i in range(4 if dev else PLAN['paired_n']):
        s=seed+1000+i
        for mass in PLAN['mass_kg']:
            yield 'B',str(mass),s,'base',mass,1.,'smooth'
        for mu in PLAN['mu']:
            yield 'C',str(mu),s,'base',.03,mu,'smooth'
        for region in ['center','edge']:
            yield 'D',region,s+1000,region,.03,1.,'smooth'
        for mode in ['smooth','step']:
            yield 'E',mode,s,'base',.03,1.,mode


def trial(case):
    group,level,seed,region,mass,mu,mode=case
    x,y=sample(seed,region)
    task=Task(scene(x,y,mass,mu),mode)
    return dict(group=group,level=level,seed=seed,region=region,mass_kg=mass,mu=mu,mode=mode,**task.run())


def ablate(dev):
    kin=Kinematics(Robot())
    rows=[]
    for i in range(9 if dev else PLAN['ik_n']):
        seed=PLAN['dev_seed' if dev else 'test_seed']+3000+i
        xyz=np.r_[sample(seed,'base'),.024]
        rng=np.random.default_rng(seed+10000)
        # 近伸直姿态来自模型连杆偏移。与常规、随机初态并列报告。
        tag=['home','extended','random'][i%3]
        start=[HOME[:5],np.array([0,1.25,-1.29+rng.uniform(-.015,.015),1.4,0]),
               rng.uniform(kin.r.lo[:5],kin.r.hi[:5])][i%3]
        for method in ('pinv','dls'):
            q,info=solve(kin,xyz,start,method=method)
            rows.append(dict(seed=seed,start=tag,q0=str(start.tolist()),target=str(xyz.tolist()),
                             method=method,q=str(q.tolist()),actual=str(kin.fk(q)[0].tolist()),**info))
    return rows


def aggregate(rows):
    groups=sorted(set((x['group'],x['level']) for x in rows))
    out=[]
    for g,l in groups:
        subset=[x for x in rows if (x['group'],x['level'])==(g,l)]
        n=len(subset)
        k=sum(x['success'] for x in subset)
        out.append(dict(group=g,level=l,n=n,successes=k,rate=k/n,
                        mean_episode_rmse_mm=np.mean([x['tcp_rmse_mm'] for x in subset]),
                        mean_duration_s=np.mean([x['duration_s'] for x in subset]),
                        drops=sum(x['drop'] for x in subset),collisions=sum(x['unexpected_collision'] for x in subset)))
    return out
