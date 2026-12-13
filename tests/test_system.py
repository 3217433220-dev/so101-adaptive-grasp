import unittest
from unittest.mock import patch
import json
import csv
from src.evaluation import lock, cases, trial
from src.grasp_fsm import Task, CFG
from src.robot_model import Robot, ROOT, np, HOME
from src.simulation import scene
from src.kinematics import Kinematics
from src.inverse_kinematics import solve
from src.trajectory import blend


class System(unittest.TestCase):
    def test_model(self):
        r=scene()
        self.assertEqual((r.m.nq,r.m.nv,r.m.nu,r.m.neq),(13,12,6,0))
        self.assertEqual(len(set(r.u)),6)
        self.assertAlmostEqual(r.m.body('red').mass.item(),.03)
        self.assertGreater(r.m.geom('fixed_jaw_box3').priority.item(),r.m.geom('red').priority.item())

    def test_jacobian(self):
        k=Kinematics(scene())
        p,R=k.fk(HOME)
        J,_=k.jac()
        eps=1e-6
        fd=np.column_stack([(k.fk(HOME+eps*v)[0]-k.fk(HOME-eps*v)[0])/(2*eps)
                            for v in np.eye(6)[:5]])
        np.testing.assert_allclose(J,fd,atol=1e-8)
        np.testing.assert_allclose(R.T@R,np.eye(3),atol=1e-10)

    def test_ik(self):
        k=Kinematics(Robot())
        for target,expected in [([.21,.06,.024],True),([.8,0,.02],False)]:
            q,info=solve(k,target,HOME)
            self.assertEqual(info['ok'],expected)
            self.assertTrue(np.all((q>=k.r.lo[:5])&(q<=k.r.hi[:5])))

    def test_blend(self):
        self.assertEqual((blend(0),blend(1)),(0,1))
        self.assertTrue(np.all(np.diff(blend(np.linspace(0,1)))>=0))

    def test_sort(self):
        task=Task(scene(multi=True))
        for color in ('red','blue'):
            row=task.run(color)
            self.assertTrue(row['success'] and row['lift'] and row['grasp'])
            self.assertFalse(row['unexpected_collision'])
        for color in ('red','blue'):
            p=task.r.d.body(color).xpos
            self.assertLess(np.linalg.norm(p[:2]-task.r.m.geom(color+'_zone').pos[:2]),.035)

    def test_failures(self):
        self.assertEqual(Task(scene(.35,0)).run()['reason'],'ik_failed')
        with patch.dict(CFG,max_time_s=.1):
            self.assertEqual(Task(scene()).run()['reason'],'timeout')
        with patch.dict(CFG,grip_rad=.8):
            self.assertEqual(Task(scene()).run()['reason'],'no_bilateral_contact')

    def test_archive(self):
        base=ROOT/'results/final'
        self.assertEqual(lock(),json.loads((base/'freeze.json').read_text()))
        with open(base/'trials.csv') as f:
            rows=list(csv.DictReader(f))
        jobs=list(cases(False))
        self.assertEqual(len(rows),len(jobs))
        for i in [0,119,120,161,-1]:
            self.assertEqual({k:str(v) for k,v in trial(jobs[i]).items()},rows[i])

if __name__=='__main__':
    unittest.main()
