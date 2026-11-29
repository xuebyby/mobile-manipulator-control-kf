import math
import unittest
from controllers.braking import approach_scale, stopping_bound, certify_braking
from controllers.robot_plant import RobotPlant

class BrakingTests(unittest.TestCase):
    def test_smooth_approach(self):
        scales=[approach_scale(t,[1.]) for t in (.2,.4,.6,.8,1.)]
        self.assertEqual(scales,sorted(scales,reverse=True))
        self.assertAlmostEqual(scales[0],1.)
        self.assertAlmostEqual(scales[-1],.12)
    def test_infinite_coast_bound(self):
        p=RobotPlant((0,0),(0,0));p.velocity=[1.,0.,0.,0.]
        bound=stopping_bound(p,.02)
        for _ in range(200): p.step((0,0),(0,0),.02)
        self.assertAlmostEqual(p.base[0],bound,places=10)
    def test_guard_rejects_unsafe_coast_without_mutation(self):
        p=RobotPlant((.10,0),(0,0));p.velocity=[-1.,0.,0.,0.]
        clearance=lambda b,q,c,r:min(b[0],c[0])
        self.assertLessEqual(certify_braking(p,clearance,.02),.06)
        self.assertEqual(p.base,[.10,0])
        self.assertEqual(p.velocity,[-1.,0.,0.,0.])
    def test_stationary_safe(self):
        p=RobotPlant((.1,0),(0,0))
        self.assertGreater(certify_braking(p,lambda *args:.1,.02),.06)

if __name__=='__main__': unittest.main()
