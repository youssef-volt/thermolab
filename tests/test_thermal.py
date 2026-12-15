import json
from pathlib import Path
import unittest

import numpy as np

import bench
from thermal import AMBIENT, CONTROLLERS, DT, MAX_W, NOMINAL, lqr, metrics, simulate


class ThermalTest(unittest.TestCase):
    def test_inter_node_transfer_cancels_in_total_stored_energy(self):
        initial = np.array([52., 34.])
        watts, extraction = 67., 14.
        end = NOMINAL.step(initial, watts, AMBIENT, extraction)
        mass = [NOMINAL.plate_j_per_k, NOMINAL.load_j_per_k]
        loss = np.dot(initial - AMBIENT,
                      [NOMINAL.plate_loss_w_per_k, NOMINAL.load_loss_w_per_k])
        self.assertAlmostEqual(np.dot(end - initial, mass), DT * (watts - loss - extraction))

    def test_equilibrium_and_linear_model_match_plant(self):
        state, u = NOMINAL.equilibrium(47)
        a, b = NOMINAL.linear()
        np.testing.assert_allclose(NOMINAL.step(state + AMBIENT, u, AMBIENT), state + AMBIENT)
        np.testing.assert_allclose(a @ state + b * u, state)

    def test_scalar_riccati_known_solution(self):
        phi = (1 + np.sqrt(5)) / 2
        np.testing.assert_allclose(lqr(np.array([[1.]]), np.array([1.]), np.array([[1.]]), 1),
                                   [phi / (phi + 1)], atol=1e-8)

    def test_all_controllers_stay_within_power_bounds(self):
        for scenario in bench.SCENARIOS:
            for name in CONTROLLERS:
                with self.subTest(scenario=scenario, name=name):
                    run = simulate(name, scenario, 1)
                    self.assertTrue(np.isfinite(run).all())
                    self.assertGreaterEqual(run[:, 4].min(), 0)
                    self.assertLessEqual(run[:, 4].max(), MAX_W)
                    m = metrics(run)
                    self.assertAlmostEqual(m['heater_wh'], DT * run[:-1, 4].sum() / 3600)
                    self.assertIsNotNone(m['first_within_1c_s'])

    def test_seed_reproduces_run_and_changes_noise(self):
        one = simulate('PID', 'draft', 1)
        np.testing.assert_array_equal(one, simulate('PID', 'draft', 1))
        self.assertFalse(np.array_equal(one[:, 4], simulate('PID', 'draft', 2)[:, 4]))

    def test_results_match_readme(self):
        root = Path(__file__).resolve().parents[1]
        rows = json.loads((root / 'results/bench.json').read_text())
        sample = {(r['scenario'], r['controller'], r['seed']) for r in rows}
        self.assertEqual(len(rows), len(sample))
        self.assertEqual(sample, {(s, c, k) for s in bench.SCENARIOS for c in CONTROLLERS
                                  for k in bench.SEEDS})
        self.assertIn(bench.table(rows), (root / 'README.md').read_text())
        for name in CONTROLLERS:
            saved = next(r for r in rows if r['controller'] == name and r['scenario'] == 'cold load'
                         and r['seed'] == 11)
            fresh = metrics(simulate(name, 'cold load', 11))
            for k, v in fresh.items():
                self.assertAlmostEqual(v, saved[k], places=8)


if __name__ == '__main__':
    unittest.main()
