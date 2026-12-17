import json
from pathlib import Path
import unittest

import numpy as np

import bench
from thermal import (AMBIENT, CONTROLLERS, DT, MAX_W, NOMINAL, SensorLag, lqr, metrics,
                     simulate)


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

    def test_a_sensor_with_no_lag_reports_the_node_it_is_on(self):
        lag = SensorLag(0.0)
        truth = np.array([41.0, 33.0])
        np.testing.assert_allclose(lag(truth), truth)
        # and every published number is computed with that sensor, so the lag changes nothing
        a = simulate('PID', 'nominal', 3)
        b = simulate('PID', 'nominal', 3, sensor_tau_s=0.0)
        np.testing.assert_allclose(a, b)

    def test_the_lag_follows_a_step_at_its_own_time_constant(self):
        tau = 10.0
        lag = SensorLag(tau)
        lag(np.zeros(2))
        reached = []
        for _ in range(int(round(tau / DT))):
            reached.append(lag(np.full(2, 10.0))[0])
        # one time constant in, a first-order lag has covered 1 - 1/e of the step
        self.assertAlmostEqual(reached[-1], 10.0 * (1 - np.exp(-1.0)), places=2)
        for _ in range(60):
            value = lag(np.full(2, 10.0))[0]
        self.assertAlmostEqual(value, 10.0, places=3)

    def test_a_slow_sensor_costs_every_controller_its_overshoot(self):
        over = {}
        for tau in (0.0, 30.0):
            for name in CONTROLLERS:
                runs = [metrics(simulate(name, 'nominal', seed, sensor_tau_s=tau))
                        for seed in range(4)]
                over[(tau, name)] = np.mean([m['initial_overshoot_c'] for m in runs])
        for name in CONTROLLERS:
            self.assertGreater(over[(30.0, name)], over[(0.0, name)] + 1.0,
                               '%s: %.2f -> %.2f' % (name, over[(0.0, name)], over[(30.0, name)]))
        # and the ranking the fast-sensor table shows does not depend on the lag being there
        self.assertLess(over[(0.0, 'MPC')], over[(0.0, 'LQI')])

    def test_the_readme_lag_table_is_what_bench_prints(self):
        text = (Path(__file__).resolve().parent.parent / 'README.md').read_text()
        self.assertIn(bench.lag_table(bench.lag_rows()), text)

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
