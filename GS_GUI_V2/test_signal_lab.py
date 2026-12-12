import unittest
import numpy as np

from signal_lab import experiment


class SignalTests(unittest.TestCase):
    def test_horizon_extends_same_forecast(self):
        short = experiment(horizon=3)
        long = experiment(horizon=20)
        np.testing.assert_array_equal(short.inputs,long.inputs)
        np.testing.assert_array_equal(short.forecasts,long.forecasts[:,:30])
        self.assertEqual(long.future[-1],20)
        self.assertEqual(short.past[-1],0)

    def test_no_smoothing(self):
        test = experiment(span=1)
        np.testing.assert_allclose(test.forecasts[0],test.forecasts[1],atol=1e-12)
        np.testing.assert_allclose(test.forecasts[0],test.forecasts[2],atol=1e-12)

    def test_lag(self):
        result = experiment(noise=0,span=12)
        self.assertLess(result.mean_rmse[0],1e-12)
        self.assertGreater(result.mean_rmse[1],.1)

    def test_shared_noise(self):
        a,b=experiment(span=3),experiment(span=18)
        np.testing.assert_array_equal(a.inputs[0],b.inputs[0])
        np.testing.assert_array_equal(a.forecasts[0],b.forecasts[0])
        self.assertLess(a.mean_rmse[1],a.mean_rmse[0])
        self.assertTrue(np.all(a.low<=a.high))

    def test_band_order_and_coverage(self):
        r = experiment()
        self.assertTrue(np.all((r.low <= r.inner_low) & (r.inner_low <= r.forecasts)))
        self.assertTrue(np.all((r.high >= r.inner_high) & (r.inner_high >= r.forecasts)))
        np.testing.assert_allclose(r.metrics[:,5:],np.tile([50,90],(3,1)),atol=4)
        self.assertTrue(np.all(r.metrics[:,1] <= r.metrics[:,0]))
        self.assertTrue(np.all(r.metrics[:,2] >= r.metrics[:,0]))

    def test_calibration_is_separate(self):
        from signal_lab import score, TOTAL, CALIBRATION
        errors = np.zeros((3,TOTAL,10))
        errors[:,0] = 10
        errors[:,1:1+CALIBRATION] = 2
        errors[:,1+CALIBRATION:] = 3
        radii, test, coverage = score(errors)
        self.assertTrue(np.all(radii==2))
        self.assertTrue(np.all(test==3))
        self.assertTrue(np.all(coverage==0))

    def test_csv(self):
        import csv
        import tempfile
        from pathlib import Path
        from signal_lab import export_scores
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)/'scores.csv'
            export_scores(path,experiment(horizon=20),{'horizon':20})
            with path.open(encoding='utf8') as stream:
                rows = list(csv.DictReader(stream))
            self.assertEqual(len(rows),600)
            self.assertEqual(float(rows[-1]['lead_seconds']),20)
            self.assertEqual(int(rows[-1]['test_trials']),500)
