import math
import sys
import unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'eval'))
from metrics import world_pose,local_pose,interpolate,touches_box,target_errors,estimation_metrics,read_world,count_contact_episodes,target_visible,continuous_hold

class MetricsTests(unittest.TestCase):
    def test_frame_rotation_and_inverse(self):
        origin=(3,-4,math.pi/2);point=(2,1,.3)
        actual=world_pose(point,origin)
        self.assertAlmostEqual(actual[0],2);self.assertAlmostEqual(actual[1],-2)
        for a,b in zip(local_pose(actual,origin),point):self.assertAlmostEqual(a,b)
    def test_yaw_interpolation_wrap(self):
        sample=interpolate([(0,0,0,3.1),(.2,2,0,-3.1)],.1)
        self.assertAlmostEqual(sample[0],1)
        self.assertAlmostEqual(abs(sample[2]),math.pi)
        self.assertIsNone(interpolate([(0,0,0,0),(2,0,0,0)],1))
    def test_body_collision_rotation(self):
        wall=(.4,0,-1,.1,1,1)
        self.assertFalse(touches_box((0,0,0),-1,wall))
        self.assertTrue(touches_box((.05,0,0),-1,wall))
        self.assertFalse(touches_box((.05,0,math.pi/2),-1,wall))
    def test_true_target_surface_distance(self):
        distance,offset=target_errors((0,0,0),(1.315,0,-1,.05,.24,.24))
        self.assertAlmostEqual(distance,1);self.assertAlmostEqual(offset,0)
        self.assertIsNone(target_errors((0,0,math.pi),(1.315,0,-1,.05,.24,.24))[1])
    def test_absolute_rmse_does_not_realign_final_drift(self):
        truth=[(0,5,5,0),(.1,5.1,5,0),(.2,5.2,5,0)]
        estimates=[(0,0,0,0),(.1,.2,0,0),(.2,.4,0,0)]
        result,_=estimation_metrics(truth,estimates,(5,5,0),.2)
        self.assertAlmostEqual(result['position_rmse_m'],math.sqrt(.05/3))
        self.assertAlmostEqual(result['final_position_error_m'],.2)
    def test_contact_sources_merge_without_losing_disjoint_events(self):
        self.assertEqual(count_contact_episodes([1.,1.02,3.,4.]),3)

    def test_target_occlusion_rejected(self):
        target=(1.315,0,-1,.05,.24,.24)
        self.assertTrue(target_visible((0,0,0),target,[target]))
        self.assertFalse(target_visible((0,0,0),target,[target,(.7,0,-1,.05,1,1)]))
        self.assertFalse(target_visible((0,0,math.pi),target,[target]))

    def test_physical_hold_ignores_detector_delivery_gaps(self):
        samples=[(i*.04,True) for i in range(151)]
        self.assertAlmostEqual(continuous_hold(samples,6),6)
        interrupted=[(i*.04,i!=100) for i in range(151)]
        self.assertLess(continuous_hold(interrupted,6),2.1)
        self.assertEqual(continuous_hold(samples,7),0)
        missing_truth=[(0,True),(5,True),(5.04,True)]
        self.assertAlmostEqual(continuous_hold(missing_truth,5.04),.04)

    def test_worlds_have_one_target(self):
        for maze in ('a','b'):
            boxes,target=read_world(Path(__file__).resolve().parents[1]/'worlds'/f'maze_{maze}.sdf')
            self.assertGreater(len(boxes),10);self.assertIsNotNone(target)

if __name__=='__main__':unittest.main()
