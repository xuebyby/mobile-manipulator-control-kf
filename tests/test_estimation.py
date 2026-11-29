import unittest,math
from controllers.estimation import SensorEstimator
from controllers.robot_plant import RobotPlant

class EstimationTests(unittest.TestCase):
 def test_seed_pair(self):
  p=RobotPlant((1,2),(0,3));a=SensorEstimator(4,'raw');b=SensorEstimator(4,'kf')
  for _ in range(20):self.assertEqual(a.observe(p,.02)[2],b.observe(p,.02)[2])
 def test_stationary_estimation(self):
  p=RobotPlant((1,2),(0,3));s=SensorEstimator(12,'kf');raw=[];filtered=[]
  for i in range(500):
   x,v,z=s.observe(p,.02)
   if i>100:raw.append((z[0]-1)**2);filtered.append((x[0]-1)**2)
   self.assertTrue(all(row[2]>=0 and row[4]>=0 for row in s.states))
  self.assertLess(sum(filtered),sum(raw)*.5)
if __name__=='__main__':unittest.main()
