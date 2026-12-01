"""Regression tests for the saved-run load and motion model."""
import unittest

import numpy as np

from load_dynamics import classify, evaluate_joint, fit_joint, fit_reference, segments_for


def trial(repeat, direction):
    rows = []
    for i in range(30 * 42):
        t = i / 30
        first, second = 10 + 2 * t, 87 - 1.6 * t
        perturbation = 300 * direction if 12 <= t < 16 else 0
        readings = zip(("a", "b"), (first, second), (first + 3, second - 3),
                       (600 + 1.5 * first + perturbation, -620 + 1.5 * second - perturbation))
        motors = {name: {"online": True, "position": p, "goal": goal, "current_signed": load}
                  for name, p, goal, load in readings}
        rows.append({"t": t, "motors": motors,
                     "q_deg": {"pip": 68. if perturbation else 2 * first, "dip": 3 * second}})
    return {"metadata": {"repeat": repeat, "case": "free"}, "rows": rows}


class LoadDynamicsTest(unittest.TestCase):
    def setUp(self):
        self.segments = list(segments_for([trial(1, 1), trial(2, -1), trial(3, 1)],
                                          ["a", "b"], ["pip", "dip"], 1 / 30))
        reference = fit_reference(self.segments[:2])
        self.labels = [classify(segment, reference) for segment in self.segments]

    def test_load_changes_that_cancel_in_the_sum(self):
        for segment, (_, stable, candidate) in zip(self.segments, self.labels):
            time = segment.time
            self.assertTrue(np.all(stable[(3 < time) & (time < 9)]))
            self.assertTrue(np.all(candidate[(13 < time) & (time < 15)]))
            self.assertFalse(np.any(candidate[(16.1 < time) & (time < 16.5)]))

    def test_only_the_constrained_joint_loses_motion(self):
        models = [fit_joint(self.segments[:2], self.labels[:2], i, [-360., 360.]) for i in range(2)]
        self.assertLess(models[0]["motion_gain"], .1)
        self.assertGreater(models[1]["motion_gain"], .9)
        scores, windows = evaluate_joint(self.segments[2:], self.labels[2:], 0, models[0])
        self.assertGreater(windows["observed_stationary_windows"], 0)
        candidate = scores[3]["candidate"]
        self.assertLess(candidate["limited_rmse_deg"], candidate["encoder_only_rmse_deg"])

    def test_missing_angles_do_not_fit_a_motion_rule(self):
        for segment in self.segments:
            segment.angles[:, 0] = np.nan
        model = fit_joint(self.segments[:2], self.labels[:2], 0, [-360., 360.])
        self.assertEqual(model["training_observed_frames"], 0)
        self.assertNotIn("coefficients", model)


if __name__ == "__main__":
    unittest.main()
