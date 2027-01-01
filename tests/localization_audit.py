import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"evaluation/navigation"))
from localization_audit import aligned, events


class Comparison(unittest.TestCase):
    def test_timestamp_wrap_and_no_extrapolation(self):
        truth = [[1,0,1,np.deg2rad(179)], [1.02,.06,1,np.deg2rad(-179)], [1.08,.24,1,0]]
        rows = [dict(t="1.02",pose_t=str(t),x=".03",y="1.01",yaw=str(-np.pi))
                for t in [.98,1.01,1.05,1.10]]
        diff = aligned(rows,truth)
        np.testing.assert_allclose(diff[1],[0,1,0],atol=1e-10)
        self.assertTrue(np.isnan(diff[[0,2,3]]).all())

    def test_recovery(self):
        t = np.arange(9)*.02
        good = np.array([False,True,False,False,True,False,True,False,False])
        ev = events(t,good,.02,.16,['test']*9,['drive']*9)
        self.assertEqual([x['seconds'] for x in ev],[.04,.02,.02])
        self.assertIsNone(ev[-1]['recovered'])


if __name__=='__main__':
    unittest.main()
