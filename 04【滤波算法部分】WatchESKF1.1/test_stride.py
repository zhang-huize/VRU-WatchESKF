import unittest
import realtime
from step_length import StepLength

class CalibrationTest(unittest.TestCase):
    @staticmethod
    def point(s,t,length=.70,turn=False,sd=4.):
        return s.measure(t,40+2*t*length/111195,116.,sd,2*length,1.,turn,1.31)

    def test_delayed_update_and_sizes(self):
        for length in [.43,.70,.91]:
            s=StepLength()
            for t in range(15):self.point(s,t,length)
            self.assertAlmostEqual(s.length,length)
            self.assertEqual(s.weight,0.)
            for t in range(15,44):z=self.point(s,t,length)
            self.assertAlmostEqual(s.weight,.6,places=6)
            self.assertAlmostEqual(z,2*length+.24*(1.31-2*length),places=6)
            self.point(s,44,length,True)
            self.assertAlmostEqual(s.weight,.3)
            self.assertFalse(s.path)
            self.point(s,240,length)
            self.assertIsNone(s.length)

    def test_quality_and_breaks(self):
        s=StepLength()
        for t in range(45):self.point(s,t,turn=t%9==8,sd=15 if t%10==0 else 4)
        self.assertIsNone(s.length)
        for t in range(50,65):s.measure(t,40.,116.,4.,1.3,1.,False,1.31)
        self.assertIsNone(s.length)
        s.measure(65,40.,116.,4.,0.,None,False,None)
        self.assertFalse(s.path)
        for t in range(66,81):self.point(s,t)
        self.assertIsNotNone(s.length)
        self.assertIsNone(StepLength().length)

    def test_scatter_and_missing(self):
        s=StepLength()
        s.samples.extend([.5,.6,.7])
        s.updated=1.
        self.point(s,2)
        self.assertLess(s.weight,.3)
        self.assertEqual(s.measure(3,40,116,4,0,None,False,None),0)
        self.assertEqual(s.weight,0)
