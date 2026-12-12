import unittest

import numpy as np
from state_lab import PAST, SIGNALS, run_lab


class StateTests(unittest.TestCase):
    def test_independent_of_horizon(self):
        for name in SIGNALS:
            short = run_lab(name, horizon=1, loss=15)
            long = run_lab(name, horizon=20, loss=15)
            np.testing.assert_array_equal(short.observed,long.observed)
            np.testing.assert_array_equal(short.truth,long.truth[:len(short.time)])
            np.testing.assert_array_equal(short.kalman,long.kalman[:len(short.time)])
            self.assertTrue(np.all(long.kalman[PAST:] == long.kalman[PAST-1]))
            self.assertTrue(np.all(long.gain[PAST:] == 0))
            self.assertTrue(np.all(np.diff(long.radius[PAST-1:])>0))

    def test_dropout(self):
        result = run_lab(gap=True)
        mask = (result.time>=-9) & (result.time < -6)
        self.assertEqual(np.isnan(result.observed).sum(),30)
        self.assertTrue(np.all(result.gain[mask]==0))
        self.assertTrue(np.all(np.diff(result.radius[mask])>0))
        self.assertEqual(np.ptp(result.kalman[mask]),0)
        self.assertGreater(result.gain[result.time==-6][0],0)

    def test_filter_controls_do_not_affect_signal(self):
        a = run_lab()
        b = run_lab(drift=.8,alpha=.7)
        np.testing.assert_array_equal(a.observed,b.observed)
        np.testing.assert_array_equal(a.truth,b.truth)
        self.assertFalse(np.array_equal(a.kalman,b.kalman))
        self.assertFalse(np.array_equal(a.ema,b.ema))

    def test_extremes(self):
        r = run_lab(loss=100,noise=0)
        self.assertTrue(np.all(np.isnan(r.observed)))
        self.assertTrue(np.all(r.kalman==0))
        self.assertTrue(np.isfinite(r.errors).all())
        precise = run_lab(noise=0)
        np.testing.assert_allclose(precise.kalman[:PAST],precise.truth[:PAST],atol=1e-13)
        self.assertTrue(np.all(precise.radius[:PAST]==0))

    def test_reference_coverage(self):
        r = run_lab()
        np.testing.assert_allclose(r.coverage,90,atol=4)
        self.assertLess(r.errors[0,0],.5)
