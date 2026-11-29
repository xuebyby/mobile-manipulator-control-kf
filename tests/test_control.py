import unittest
import math
from controllers.base_controller import OmniBasePI
from controllers.arm_controller import JointPI
from controllers.robot_plant import RobotPlant
from controllers.control_manager import execute
from mobile_manipulator import SCENES

class ControlTests(unittest.TestCase):
    def test_limits_and_windup(self):
        c=OmniBasePI()
        for _ in range(1000):
            v,e=c.compute((0,0),(100,100),(0,0),.02)
            self.assertLessEqual(math.hypot(*v),.850000001)
        self.assertEqual(c.integral,[0.,0.])
        v,_=JointPI().compute((0,0),(100,-100),(0,0),.02)
        self.assertEqual(v,[1.65,-1.65])
    def test_feedback_convergence(self):
        p=RobotPlant((.05,0),(.05,0),.9); b=OmniBasePI(); a=JointPI()
        for _ in range(500):
            p.step(b.compute(p.base,(0,0),(0,0),.02)[0],a.compute(p.joints,(0,0),(0,0),.02)[0],.02)
        self.assertLess(math.hypot(*p.base),.005)
        self.assertLess(math.hypot(*p.joints),.005)
    def test_unsafe_initial_rejected(self):
        frames=[dict(t=t,base=(0,0),joints=(0,math.pi),phase='complete') for t in (0,1)]
        self.assertEqual(execute(SCENES[0],frames,'full_pi')['status'],'unsafe_initial_state')
    def test_invalid_period(self):
        with self.assertRaises(ValueError): OmniBasePI().compute((0,0),(0,0),(0,0),0)

if __name__=='__main__': unittest.main()
