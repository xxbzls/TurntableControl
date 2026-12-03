import math
import random
import unittest
from analyze_terminal_brake import RestSCurve, choose_brake, TOLERANCE

class OfflineChecks(unittest.TestCase):
    def test_replay_crossing_requests_braking(self):
        command,active=choose_brake(-.00006794929504,.03862380981445,.00207450497,-8*.00006794929504,1)
        self.assertTrue(active);self.assertLess(command,0)

    def test_no_override_during_reference_or_other_modes(self):
        for option in [dict(finished=False),dict(enabled=False),dict(axis=2),dict(direct=True),dict(micro=True)]:
            self.assertEqual(choose_brake(-.001,.04,.002,-.008,1,**option),(.002,False))

    def test_terminal_envelope_and_quiet_hold(self):
        for error,speed,governed,requested in [(-.02,.04,.002,-.008),(-.001,.11,.002,-.008),
                (-.001,.04,.11,-.008),(-.001,.04,.002,-.11),(.5*TOLERANCE,.01,.002,0)]:
            self.assertEqual(choose_brake(error,speed,governed,requested,1),(governed,False))
        self.assertEqual(choose_brake(0,.04,0,0,1),(0,True))

    def test_random_overrides_are_bounded_and_brake_current_motion(self):
        rng=random.Random(20261107)
        for _ in range(50000):
            error,speed,governed,requested=[rng.uniform(-b,b) for b in [.015,.15,.15,.15]]
            value,active=choose_brake(error,speed,governed,requested,.08)
            if active:
                self.assertLessEqual(abs(value),.08)
                self.assertLess(speed*(value-speed),0)
                self.assertLessEqual(speed*(value-governed),0)
            else:self.assertEqual(value,governed)

    def test_rest_reference_is_monotone_and_meets_limits(self):
        for distance in [1,10,100]:
            for direction in [-1,1]:
                for vmax in [1,5,50]:
                    curve=RestSCurve(0,direction*distance,vmax,10,8,10)
                    previous=0
                    for k in range(1001):
                        x,v,a=curve.state(curve.duration*k/1000)
                        self.assertGreaterEqual(direction*(x-previous),-1e-10)
                        self.assertLessEqual(direction*x,distance+1e-8)
                        self.assertLessEqual(abs(v),vmax+1e-8)
                        self.assertLessEqual(direction*a,10+1e-8);self.assertGreaterEqual(direction*a,-8-1e-8)
                        previous=x
                    x,v,a=curve.state(curve.duration)
                    self.assertAlmostEqual(x,direction*distance,places=8)
                    self.assertAlmostEqual(v,0,places=8);self.assertAlmostEqual(a,0,places=8)

if __name__=='__main__':unittest.main()
