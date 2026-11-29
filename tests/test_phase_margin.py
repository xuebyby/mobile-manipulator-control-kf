import unittest
from unittest.mock import patch
import mobile_manipulator as m

class MarginTests(unittest.TestCase):
    def test_transport_envelope_independent_of_arm_margin(self):
        scene=m.SCENES[0]
        b=m.MotionTrack((0.,1.),((.71,2.),(.71,2.)))
        q=m.MotionTrack((0.,1.),(m.HOME,m.HOME))
        with patch.object(m,'MIN_CLEARANCE',.07), patch.object(m,'TRANSPORT_CLEARANCE',.10):
            self.assertLessEqual(m.overlap_clearance(scene,b,q,0.,1.),.07)
        with patch.object(m,'MIN_CLEARANCE',.07), patch.object(m,'TRANSPORT_CLEARANCE',.06):
            self.assertGreater(m.overlap_clearance(scene,b,q,0.,1.),.07)

    def test_target_can_use_smaller_approach_margin(self):
        scene=m.SCENES[2]
        with patch.object(m,'MIN_CLEARANCE',.07), patch.object(m,'TRANSPORT_CLEARANCE',.10), patch.object(m,'ARM_CHECK_STEP',.006):
            motions=m.arm_motion_variants(scene,(4.8,3.2),scene.pickup)
            self.assertTrue(motions)
            self.assertTrue(all(x.clearance>.07 for x in motions))

if __name__=='__main__': unittest.main()
