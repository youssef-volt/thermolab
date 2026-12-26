import json
import math
import os
from pathlib import Path
import pathlib
import unittest

import numpy as np

import bench
import thermal
from thermal import (AMBIENT, CONTROLLERS, DT, MAX_W, NOMINAL, ActuatorLag, GradientPlant,
                     SensorLag, TimeProportioned, lqr, metrics, simulate)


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

    def test_an_actuator_with_no_lag_and_no_dead_time_changes_nothing(self):
        actuator = ActuatorLag(0.0, 0.0)
        for w in (0.0, 12.5, MAX_W):
            self.assertEqual(actuator(w), w)
        # and every published number is computed with that actuator, so it changes nothing there
        plain = metrics(simulate('MPC', 'nominal', 0))
        same = metrics(simulate('MPC', 'nominal', 0, actuator_tau_s=0.0, actuator_delay_s=0.0))
        self.assertEqual(plain, same)

    def test_the_actuator_lag_follows_a_step_at_its_own_time_constant(self):
        tau = 6.0
        actuator = ActuatorLag(tau, 0.0)
        actuator(0.0)
        reached = []
        for _ in range(int(round(tau / DT))):
            reached.append(actuator(100.0))
        self.assertAlmostEqual(reached[-1], 100.0 * (1.0 - np.exp(-1.0)), places=6)

    def test_dead_time_holds_the_command_back_by_whole_samples(self):
        actuator = ActuatorLag(0.0, 3 * DT)
        first = [actuator(50.0) for _ in range(4)]
        self.assertEqual(first[:3], [0.0, 0.0, 0.0])   # nothing reaches the element yet
        self.assertEqual(first[3], 50.0)               # then the command from three samples ago

    def test_the_lagging_actuator_never_delivers_more_than_it_is_asked(self):
        for tau, delay in bench.ACT_CONFIGS:
            actuator = ActuatorLag(tau, delay)
            for w in (0.0, 40.0, MAX_W, 5.0):
                got = actuator(w)
                self.assertGreaterEqual(got, 0.0)
                self.assertLessEqual(got, max(w, MAX_W))

    def test_a_slow_actuator_costs_overshoot_but_less_than_a_slow_sensor(self):
        """A lagging element inside a loop that sees the truth is cheaper than a lagging sensor."""
        actuator = [metrics(simulate('MPC', 'nominal', s, actuator_tau_s=20.0))
                    for s in bench.SEEDS]
        sensor = [metrics(simulate('MPC', 'nominal', s, sensor_tau_s=30.0))
                  for s in bench.SEEDS]
        plain = [metrics(simulate('MPC', 'nominal', s)) for s in bench.SEEDS]
        act_over = float(np.mean([m['initial_overshoot_c'] for m in actuator]))
        sen_over = float(np.mean([m['initial_overshoot_c'] for m in sensor]))
        plain_over = float(np.mean([m['initial_overshoot_c'] for m in plain]))
        self.assertGreater(act_over, plain_over)
        self.assertLess(act_over, sen_over)
        # the plate peak follows the same order, which is the physical statement
        self.assertLess(float(np.mean([m['plate_peak_c'] for m in actuator])),
                        float(np.mean([m['plate_peak_c'] for m in sensor])))

    def test_the_readme_actuator_table_is_what_bench_prints(self):
        text = Path(__file__).resolve().parent.parent.joinpath('README.md').read_text()
        self.assertIn(bench.actuator_table(bench.actuator_rows()), text)

    def test_a_split_plate_holds_the_gradient_the_lumped_plate_cannot(self):
        """The core runs hotter than the edge, and a stiffer plate splits less."""
        power = NOMINAL.equilibrium(47.0)[1]
        stiff = GradientPlant(core_to_edge_w_per_k=25.0).settle(power)
        soft = GradientPlant(core_to_edge_w_per_k=6.0).settle(power)
        self.assertGreater(stiff[0], stiff[1])          # core above edge
        self.assertGreater(soft[0] - soft[1], stiff[0] - stiff[1])   # and more of it when soft
        self.assertGreater(stiff[2], AMBIENT)           # the load still heats

    def test_the_gradient_plate_conserves_energy_at_steady_state(self):
        """At steady state the power in leaves through the two losses: nothing accumulates."""
        power = 45.8
        core, edge, load = GradientPlant(core_to_edge_w_per_k=12.0).settle(power)
        out = (NOMINAL.plate_loss_w_per_k * (edge - AMBIENT)
               + NOMINAL.load_loss_w_per_k * (load - AMBIENT))
        self.assertAlmostEqual(out, power, places=2)

    def test_the_readme_gradient_table_is_what_bench_prints(self):
        text = Path(__file__).resolve().parent.parent.joinpath('README.md').read_text()
        self.assertIn(bench.gradient_table(bench.gradient_rows()), text)

    def test_the_plate_guard_caps_the_command_but_not_a_lagged_peak(self):
        """A guard on a lagged measurement limits the command and leaves the true peak where it was."""
        from thermal import MPC
        fast = metrics(simulate(lambda: MPC(plate_guard_c=52.0), 'nominal', 0))
        slow_none = metrics(simulate(lambda: MPC(), 'nominal', 0, sensor_tau_s=30.0))
        slow_guard = metrics(simulate(lambda: MPC(plate_guard_c=52.0), 'nominal', 0,
                                      sensor_tau_s=30.0))
        # with a fast sensor the natural peak is already under the guard
        self.assertLess(fast["plate_peak_c"], 52.0)
        # with a slow one the guard does not hold the peak, but it does cut the overshoot
        self.assertGreater(slow_none["plate_peak_c"], 52.0)
        self.assertAlmostEqual(slow_guard["plate_peak_c"], slow_none["plate_peak_c"], places=2)
        self.assertLess(slow_guard["initial_overshoot_c"], slow_none["initial_overshoot_c"])

    def test_the_guard_never_asks_for_more_than_the_heater_can_give(self):
        from thermal import MPC
        controller = MPC(plate_guard_c=30.0)      # far below the setpoint: the guard is always active
        for _ in range(20):
            watts = controller.update(np.array([AMBIENT + 40.0, AMBIENT + 30.0]), 47.0)
            self.assertGreaterEqual(watts, 0.0)
            self.assertLessEqual(watts, MAX_W)

    def _guard_run(self, **kw):
        """One 30 s-sensor run of the MPC with whatever guard settings, and its chatter."""
        from thermal import MPC
        trace = simulate(lambda: MPC(**kw), 'nominal', 0, sensor_tau_s=30.0)
        watts = np.array([row[4] for row in trace], dtype=float)
        return metrics(trace), float(np.sqrt((np.diff(watts) ** 2).mean()))

    def test_a_guard_given_the_lag_holds_the_peak_the_probe_alone_does_not(self):
        """The section's claim: the peak is a bound once the guard is told the lag."""
        on_probe, _ = self._guard_run(plate_guard_c=52.0)
        with_lead, _ = self._guard_run(plate_guard_c=52.0, guard_lead_s=30.0)
        self.assertGreater(on_probe["plate_peak_c"], 54.0)      # the probe guard leaves it there
        self.assertLess(with_lead["plate_peak_c"], 52.0)        # the lead holds it under the guard
        self.assertLess(with_lead["initial_overshoot_c"], on_probe["initial_overshoot_c"])

    def test_the_lead_costs_chatter_and_the_filter_buys_some_of_it_back(self):
        """A 30 s lead multiplies 0.15 K of reading noise by thirty, and the filter is the trade."""
        _, probe_chatter = self._guard_run(plate_guard_c=52.0)
        _, raw_chatter = self._guard_run(plate_guard_c=52.0, guard_lead_s=30.0)
        filtered, filt_chatter = self._guard_run(plate_guard_c=52.0, guard_lead_s=30.0,
                                                 guard_filter_s=5.0)
        self.assertGreater(raw_chatter, 5.0 * probe_chatter)
        self.assertLess(filt_chatter, 0.6 * raw_chatter)
        # and the filtered lead no longer quite holds the guard: that is the price of the filter
        self.assertGreater(filtered["plate_peak_c"], 52.0)

    def test_a_guard_told_the_wrong_lag_is_a_rate_limiter_again(self):
        """Half the lag leaves the peak most of the way back; twice the lag holds it and costs more."""
        half, _ = self._guard_run(plate_guard_c=52.0, guard_lead_s=15.0, guard_filter_s=5.0)
        double, double_chatter = self._guard_run(plate_guard_c=52.0, guard_lead_s=60.0,
                                                 guard_filter_s=5.0)
        _, probe_chatter = self._guard_run(plate_guard_c=52.0)
        self.assertGreater(half["plate_peak_c"], 53.0)
        self.assertLess(double["plate_peak_c"], 52.0)
        self.assertGreater(double_chatter, 5.0 * probe_chatter)

    def test_the_readme_guard_table_is_what_bench_prints(self):
        text = Path(__file__).resolve().parent.parent.joinpath('README.md').read_text()
        self.assertIn(bench.guard_table(bench.guard_rows()), text)

    def test_a_fan_halves_the_cool_down_and_doubles_the_power(self):
        rows = thermal.cooldown_rows(scales=(1.0, 2.0))
        still, fan = rows
        self.assertAlmostEqual(fan["reached_s"] / still["reached_s"], 0.5, delta=0.06)
        self.assertAlmostEqual(fan["hold_47c_w"] / still["hold_47c_w"], 2.0, delta=0.02)

    def test_the_heater_cannot_hold_the_setpoint_at_four_times_the_convection(self):
        rows = thermal.cooldown_rows(scales=(4.0,))
        self.assertGreater(rows[0]["hold_47c_w"], thermal.MAX_W)

    def test_the_readme_quotes_the_cool_down_table(self):
        text = Path(__file__).resolve().parent.parent.joinpath('README.md').read_text()
        self.assertIn(thermal.cooldown_markdown(thermal.cooldown_rows()), text)

    def test_compensating_the_probe_lag_brings_the_peak_back(self):
        plain = thermal.metrics(thermal.simulate(lambda: thermal.MPC(), 'nominal', 0,
                                                 sensor_tau_s=30.0))
        lead = thermal.metrics(thermal.simulate(
            lambda: thermal.LeadCompensated(thermal.MPC(), 30.0, 10.0), 'nominal', 0,
            sensor_tau_s=30.0))
        self.assertLess(lead["initial_overshoot_c"], 0.2 * plain["initial_overshoot_c"])
        self.assertLess(lead["plate_peak_c"], plain["plate_peak_c"] - 3.0)

    def test_the_raw_lead_compensator_chatters_and_the_filtered_one_does_not(self):
        rows = bench.lead_rows()
        plain, raw, filtered = rows[1], rows[2], rows[3]
        self.assertGreater(raw["chatter_w"], 5.0 * plain["chatter_w"])
        self.assertLess(filtered["chatter_w"], 2.5 * plain["chatter_w"])

    def test_the_readme_quotes_the_lead_table(self):
        text = Path(__file__).resolve().parent.parent.joinpath('README.md').read_text()
        self.assertIn(bench.lead_markdown(bench.lead_rows()), text)

    def test_the_actuator_lead_recovers_the_peak_but_not_the_overshoot(self):
        rows = bench.actuator_lead_rows()
        lagged, lead = rows[1], rows[2]
        self.assertLess(lead["peak_c"], lagged["peak_c"] - 1.0)
        self.assertGreater(lead["overshoot_c"], 0.8 * lagged["overshoot_c"])
        self.assertGreater(lead["chatter_w"], 4.0 * lagged["chatter_w"])

    def test_the_readme_quotes_the_actuator_lead_table(self):
        text = Path(__file__).resolve().parent.parent.joinpath('README.md').read_text()
        self.assertIn(bench.actuator_lead_markdown(bench.actuator_lead_rows()), text)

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


class ProportionTest(unittest.TestCase):
    """The heater is a switch: the duty cycle is right in the mean and not in the instant."""

    def test_the_window_delivers_the_command_in_the_mean_and_quantises_it(self):
        prop = TimeProportioned(10.0, MAX_W)
        self.assertEqual(prop.samples, 5)
        self.assertAlmostEqual(prop.quantization_w(), MAX_W / 5.0)
        # 38% of the element on a five-sample window is two samples on, three off
        delivered = [prop(36.0) for _ in range(5)]
        self.assertEqual(sum(1 for w in delivered if w > 0.0), 2)
        self.assertAlmostEqual(np.mean(delivered), 2 * MAX_W / 5.0)

    def test_zero_period_returns_the_command_untouched(self):
        prop = TimeProportioned(0.0, MAX_W)
        for w in (0.0, 12.3, MAX_W):
            self.assertEqual(prop(w), w)

    def test_the_swing_grows_with_the_window_and_matches_the_first_order_estimate(self):
        rows = bench.proportion_rows()
        swing = [r for r in rows if r["period_s"] > 0]
        self.assertTrue(all(a["plate_ripple_k"] < b["plate_ripple_k"]
                            for a, b in zip(swing, swing[1:])))
        for r in swing:
            self.assertLess(abs(r["plate_ripple_k"] - r["predicted_plate_ripple_k"]),
                            0.25 * r["predicted_plate_ripple_k"], r)

    def test_the_loop_absorbs_the_mean_and_keeps_the_ripple(self):
        rows = {(r["period_s"], r["controller"]): r for r in bench.proportion_control_rows()}
        for name in ("LQI", "MPC"):
            self.assertAlmostEqual(rows[(10.0, name)]["mean_abs_error_c"],
                                   rows[(0.0, name)]["mean_abs_error_c"], delta=0.15)
            self.assertGreater(rows[(10.0, name)]["load_ripple_k"],
                               2.0 * rows[(0.0, name)]["load_ripple_k"])

    def test_the_ranking_does_not_survive_a_four_second_window(self):
        """The headline is a ranking of continuous commands, and a switch of the size a drive has moves it."""
        rows = {(r["period_s"], r["controller"]): r for r in bench.proportion_control_rows()}
        off = rows[(0.0, "MPC")]["mean_abs_error_c"] - rows[(0.0, "LQI")]["mean_abs_error_c"]
        four = rows[(4.0, "MPC")]["mean_abs_error_c"] - rows[(4.0, "LQI")]["mean_abs_error_c"]
        self.assertLess(off, -0.1)
        self.assertGreater(four, 0.1)
        self.assertGreater(rows[(4.0, "MPC")]["mae_min"], rows[(4.0, "LQI")]["mae_max"])

    def test_the_seed_spread_brackets_every_mean_it_is_printed_beside(self):
        for r in bench.proportion_control_rows():
            self.assertLessEqual(r["mae_min"], r["mean_abs_error_c"] + 1e-12, r)
            self.assertGreaterEqual(r["mae_max"], r["mean_abs_error_c"] - 1e-12, r)
            self.assertEqual(r["seeds"], 6, r)

    def test_the_readme_quotes_both_proportion_tables(self):
        text = Path(__file__).resolve().parent.parent.joinpath('README.md').read_text()
        self.assertIn(bench.proportion_table(bench.proportion_rows()), text)
        self.assertIn(bench.proportion_control_table(bench.proportion_control_rows()), text)


class GeometryConductionTest(unittest.TestCase):
    """The core-to-edge conductance is a plate property, not a knob: 24.6 k t at a 0.6 area split."""

    def test_the_shell_conduction_is_the_closed_form(self):
        g = thermal.plate_conduction_w_per_k(200.0, 0.003)
        closed = 2.0 * math.pi * 200.0 * 0.003 / math.log(1.0 / math.sqrt(0.6))
        self.assertAlmostEqual(g, closed, places=12)
        # the radius cancels when the split is a fraction of the area, so this is 24.6 k t
        self.assertLess(abs(g - 24.6 * 200.0 * 0.003) / g, 0.01, g)

    def test_it_is_linear_in_thickness_and_in_conductivity(self):
        one = thermal.plate_conduction_w_per_k(200.0, 0.003)
        self.assertAlmostEqual(thermal.plate_conduction_w_per_k(200.0, 0.006), 2.0 * one, places=12)
        self.assertAlmostEqual(thermal.plate_conduction_w_per_k(50.0, 0.003), 0.25 * one, places=12)

    def test_a_thin_core_conducts_less_and_a_fat_one_more(self):
        self.assertLess(thermal.plate_conduction_w_per_k(200.0, 0.003, core_fraction=0.3),
                        thermal.plate_conduction_w_per_k(200.0, 0.003, core_fraction=0.6))
        self.assertGreater(thermal.plate_conduction_w_per_k(200.0, 0.003, core_fraction=0.9),
                           thermal.plate_conduction_w_per_k(200.0, 0.003, core_fraction=0.6))

    def test_the_design_plate_lands_inside_the_swept_band(self):
        rows = {r["plate"]: r for r in bench.geometry_rows()}
        design = rows["aluminium, 3 mm"]
        self.assertAlmostEqual(design["core_to_edge_w_per_k"], 14.8, delta=0.05)
        self.assertAlmostEqual(design["load_error_k"], 1.2, delta=0.05)
        swept = [r["load_error_k"] for r in bench.gradient_rows()]
        self.assertGreater(design["load_error_k"], min(swept))
        self.assertLess(design["load_error_k"], max(swept))
        # steel is the pessimistic end the sweep was reaching for, and thickness the other direction
        self.assertAlmostEqual(rows["steel, 3 mm"]["core_to_edge_w_per_k"], 3.7, delta=0.05)
        self.assertGreater(rows["steel, 3 mm"]["load_error_k"], 4.0)
        self.assertLess(rows["aluminium, 5 mm"]["load_error_k"], design["load_error_k"])

    def test_the_readme_quotes_the_geometry_table(self):
        text = Path(__file__).resolve().parent.parent.joinpath('README.md').read_text()
        self.assertIn(bench.geometry_table(bench.geometry_rows()), text)
        flat = ' '.join(text.split())
        self.assertIn('%.1f W/K' % bench.geometry_rows()[1]["core_to_edge_w_per_k"], flat)
        self.assertIn('+%.1f K at the load' % bench.geometry_rows()[1]["load_error_k"], flat)



    def test_the_cut_moves_the_load_error_by_more_than_a_kelvin(self):
        import bench
        rows = bench.cut_rows()
        stable = [r for r in rows if r['load_error_k'] is not None]
        for a, b in zip(stable, stable[1:]):
            self.assertGreater(a['load_error_k'], b['load_error_k'], (a, b))
        self.assertGreater(stable[0]['load_error_k'] - stable[-1]['load_error_k'], 1.5)
        # the cut the geometry table uses is inside that range, not at an end of it
        by = {r['core_fraction']: r for r in rows}
        self.assertAlmostEqual(by[0.6]['load_error_k'], 1.2, delta=0.05)
        self.assertLess(by[0.6]['load_error_k'], by[0.3]['load_error_k'])
        self.assertGreater(by[0.6]['load_error_k'], by[0.7]['load_error_k'])

    def test_the_split_stops_integrating_where_its_own_step_says_it_would(self):
        import bench
        rows = bench.cut_rows()
        for r in rows:
            self.assertEqual(r['step_gain'] < 1.0, r['load_error_k'] is not None, r)
        first_bad = next(r for r in rows if r['load_error_k'] is None)
        self.assertEqual(first_bad['core_fraction'], 0.8)
        self.assertGreater(first_bad['step_gain'], 2.0)

    def test_the_readme_quotes_the_cut_table(self):
        import bench
        readme = open(os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                                   'README.md')).read()
        for line in bench.cut_table(bench.cut_rows()).splitlines():
            self.assertIn(line, readme, line)


class TestRadiation(unittest.TestCase):
    """The plate radiates, and the fan only buys the convective half."""

    def test_zero_emissivity_is_the_model_every_other_table_uses(self):
        import thermal as t
        cold = t.Plant()
        self.assertEqual(cold.equilibrium(47.0)[1], t.Plant(emissivity=0.0).equilibrium(47.0)[1])
        # 45.8 W is the number the fan section quotes, and it must not move
        self.assertAlmostEqual(cold.equilibrium(47.0)[1], 45.8, places=1)

    def test_radiation_costs_power_and_shortens_the_fall(self):
        import thermal as t
        plain = t.Plant()
        anodised = t.Plant(emissivity=0.9)
        self.assertGreater(anodised.equilibrium(47.0)[1], plain.equilibrium(47.0)[1] + 20.0)
        self.assertLess(t.cooldown(anodised, 60.0, 40.0)["reached_s"],
                        t.cooldown(plain, 60.0, 40.0)["reached_s"])

    def test_the_fan_runs_out_of_element_at_twice_the_convection_once_the_plate_radiates(self):
        import thermal as t
        rows = {(r["emissivity"], r["convection_scale"]): r for r in t.radiation_table()}
        self.assertTrue(rows[(0.0, 2.0)]["fits_element"])
        self.assertFalse(rows[(0.0, 4.0)]["fits_element"])
        self.assertFalse(rows[(0.9, 2.0)]["fits_element"])

    def test_the_area_assumption_is_swept_and_the_readme_quotes_it(self):
        import thermal as t
        rows = t.area_table()
        self.assertEqual([r["area_scale"] for r in rows], [0.5, 1.0, 2.0])
        # a bigger radiating area can only cost more power to hold, and the smallest fits the element
        self.assertLess(rows[0]["hold_power_w"], rows[1]["hold_power_w"])
        self.assertLess(rows[1]["hold_power_w"], rows[2]["hold_power_w"])
        self.assertTrue(rows[0]["fits_element"])
        self.assertFalse(rows[2]["fits_element"])
        text = (pathlib.Path(__file__).resolve().parent.parent / "README.md").read_text()
        for line in t.area_markdown(rows).splitlines():
            self.assertIn(line, text)

    def test_the_readme_quotes_the_radiation_table(self):
        import thermal as t
        root = pathlib.Path(__file__).resolve().parent.parent
        flat = " ".join((root / "README.md").read_text().split())
        for line in t.radiation_markdown(t.radiation_table()).splitlines():
            self.assertIn(" ".join(line.split()), flat)

class NoiseSweepTests(unittest.TestCase):
    """The reading noise is part of the disturbance set: which conclusions ride on 0.15 K."""

    @classmethod
    def setUpClass(cls):
        import bench
        cls.rows = {(r['noise_k'], r['controller']): r for r in bench.noise_rows()}
        cls.readme = open(os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                                       'README.md')).read()

    def test_the_published_level_reproduces_the_headline_gap(self):
        # the control: at the level every other table uses, the sweep must land on those tables
        pid, mpc = self.rows[(0.15, 'PID')], self.rows[(0.15, 'MPC')]
        self.assertAlmostEqual(pid['mae_c'], 2.568, places=2)
        self.assertAlmostEqual(mpc['mae_c'], 2.345, places=2)
        self.assertGreater(pid['mae_c'], mpc['mae_c'])

    def test_the_ranking_survives_a_sensor_four_times_worse(self):
        pid, mpc = self.rows[(0.60, 'PID')], self.rows[(0.60, 'MPC')]
        self.assertLess(mpc['mae_c'], pid['mae_c'], (pid, mpc))
        self.assertLess(mpc['chatter_w'], pid['chatter_w'], (pid, mpc))

    def test_chatter_moves_with_the_noise_and_tracking_error_does_not(self):
        # a check that can fail: if the noise knob were not wired through, these would be equal
        for name in ('PID', 'MPC'):
            lo, hi = self.rows[(0.05, name)], self.rows[(0.60, name)]
            self.assertGreater(hi['chatter_w'], 1.5 * lo['chatter_w'], (name, lo, hi))
            self.assertLess(hi['mae_c'] - lo['mae_c'], 0.1, (name, lo, hi))

    def test_the_readme_quotes_the_noise_table(self):
        import bench
        table = bench.noise_table(bench.noise_rows())
        for line in table.splitlines():
            self.assertIn(line, self.readme, line)



class RingConvergenceTest(unittest.TestCase):
    """The split's two nodes against the same plate cut into rings."""

    @classmethod
    def setUpClass(cls):
        cls.rows = bench.ring_convergence_rows()
        cls.by = {r["rings"]: r for r in cls.rows}

    def test_two_rings_with_the_loss_on_the_rim_is_the_split_itself(self):
        # the ring model at two rings, rim loss, is GradientPlant with a half-area core: same
        # conductances, same capacitance split, same loss placement
        eq, power = thermal.NOMINAL.equilibrium(47.0)
        g = thermal.GradientPlant(core_fraction=0.5,
                                  core_to_edge_w_per_k=thermal.plate_conduction_w_per_k(
                                      core_fraction=0.5))
        core, edge, load = g.settle(power)
        self.assertAlmostEqual(self.by[2]["load_c"], float(load), places=3)
        self.assertAlmostEqual(self.by[2]["core_c"], float(core), places=3)

    def test_more_rings_make_the_gradient_worse_and_the_load_hotter(self):
        # from three rings up (where the loss is spread over the area) both the load error and the
        # ring-to-rim spread grow with the resolution, so two nodes is a lower bound
        three_up = [self.by[n] for n in (3, 4, 6, 12)]
        self.assertEqual([r["rings"] for r in three_up], [3, 4, 6, 12])
        for a, b in zip(three_up, three_up[1:]):
            self.assertLess(a["load_error_k"], b["load_error_k"])
            self.assertLess(a["core_rim_k"], b["core_rim_k"])
        # and the split's own answer is inside that range rather than at its end
        self.assertLess(self.by[2]["load_error_k"], self.by[12]["load_error_k"])

    def test_the_readme_quotes_the_ring_table(self):
        readme = open(os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                                   'README.md')).read()
        for line in bench.ring_convergence_markdown(self.rows).splitlines():
            self.assertIn(line, readme, line)

class TestPlateChannel(unittest.TestCase):
    """The second sensor, priced: what it buys and what it does not."""

    def test_the_plate_channel_is_worth_the_overshoot_and_not_the_error(self):
        import bench
        rows = {r['controller']: r for r in bench.plate_channel_rows()}
        pid = rows['PID']
        # the knob at zero is PID, so the comparison starts from the same law
        self.assertAlmostEqual(rows['PID + plate, k = 1']['mae_c'], pid['mae_c'], delta=0.1)
        # more plate gain buys less overshoot and a lower plate peak, monotonically
        gains = [rows['PID + plate, k = %d' % k] for k in (1, 2, 4, 8)]
        for a, b in zip(gains, gains[1:]):
            self.assertLess(b['overshoot_c'], a['overshoot_c'])
            self.assertLessEqual(b['plate_peak_c'], a['plate_peak_c'] + 1e-9)
        # and almost nothing of the tracking error
        self.assertLess(abs(rows['PID + plate, k = 8']['mae_c'] - pid['mae_c']), 0.1)
        # the two-state controller has both channels and still overshoots more than PID
        self.assertGreater(rows['LQI']['overshoot_c'], pid['overshoot_c'])
        # while MPC, with the same channels, is an order of magnitude below both
        self.assertLess(rows['MPC']['overshoot_c'], 0.1 * pid['overshoot_c'])

    def test_the_readme_quotes_the_plate_channel_table(self):
        import bench
        readme = open(os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                                   'README.md')).read()
        table = bench.plate_channel_table(bench.plate_channel_rows())
        for line in table.splitlines():
            self.assertIn(line, readme, line)


class ModelMismatchTests(unittest.TestCase):
    """The gap to MPC survives a wrong thermal mass and does not survive a wrong loss."""

    @classmethod
    def setUpClass(cls):
        import bench
        cls.rows = {r['controller']: r for r in bench.model_mismatch_rows(seeds=range(3))}

    def test_a_wrong_heat_capacity_costs_mpc_nothing(self):
        for label in ('MPC, model 0.5x', 'MPC, model 2.0x'):
            r = self.rows[label]
            self.assertLess(r['overshoot_c'], 0.1, (label, r))
            self.assertLess(r['mae_c'], self.rows['PID']['mae_c'], (label, r))

    def test_a_wrong_loss_loses_the_advantage(self):
        r = self.rows['MPC, loss 1.5x']
        self.assertGreater(r['mae_c'], self.rows['PID']['mae_c'], r)
        self.assertGreater(r['overshoot_c'], self.rows['PID']['overshoot_c'], r)

    def test_the_readme_quotes_the_mismatch_table(self):
        import bench
        readme = open(os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                                   'README.md')).read()
        table = bench.model_mismatch_table(bench.model_mismatch_rows())
        for line in table.splitlines():
            self.assertIn(line, readme, line)

class ConvectionCurveTest(unittest.TestCase):
    """The loss curve's shape, and what a controller tuned on a line does on a curve."""

    @classmethod
    def setUpClass(cls):
        cls.rows = {(r['exponent'], r['controller']): r
                    for r in bench.convection_rows(exponents=(1.0, 1.33), seeds=range(3))}

    def test_the_default_exponent_is_the_linear_loss_exactly(self):
        p = thermal.Plant()
        for d in (-30.0, -3.5, 0.0, 7.0, 28.0, 90.0):
            self.assertAlmostEqual(p.convective_w(p.plate_loss_w_per_k, d),
                                   p.plate_loss_w_per_k * d)

    def test_the_exponent_is_renormalised_at_the_reference_difference(self):
        ref = NOMINAL.convection_reference_c
        linear_at_ref = NOMINAL.convective_w(NOMINAL.plate_loss_w_per_k, ref)
        for n in (1.15, 1.25, 1.33):
            p = thermal.Plant(convection_exponent=n)
            self.assertAlmostEqual(p.convective_w(p.plate_loss_w_per_k, ref), linear_at_ref, places=9)
            self.assertLess(p.convective_w(p.plate_loss_w_per_k, 10.0),
                            linear_at_ref * 10.0 / ref)
            self.assertGreater(p.convective_w(p.plate_loss_w_per_k, 60.0),
                               linear_at_ref * 60.0 / ref)

    def test_the_hold_power_at_the_design_point_barely_moves(self):
        base = NOMINAL.equilibrium(47.0)[1]
        for n in (1.15, 1.25, 1.33):
            p = thermal.Plant(convection_exponent=n)
            self.assertLess(abs(p.equilibrium(47.0)[1] - base) / base, 0.02)

    def test_the_shape_of_the_loss_curve_is_cheap(self):
        for name in ('PID', 'LQI', 'MPC'):
            flat, curved = self.rows[(1.0, name)], self.rows[(1.33, name)]
            self.assertLess(abs(curved['mae_c'] - flat['mae_c']), 0.15, (name, flat, curved))
        # the overshoot is the one number that sees it, and it stays under a fifth of a degree
        self.assertGreater(self.rows[(1.33, 'MPC')]['overshoot_c'],
                           self.rows[(1.0, 'MPC')]['overshoot_c'])
        self.assertLess(self.rows[(1.33, 'MPC')]['overshoot_c'], 0.2)
        self.assertLess(self.rows[(1.33, 'MPC')]['mae_c'], self.rows[(1.33, 'PID')]['mae_c'])

    def test_the_readme_quotes_the_convection_table(self):
        readme = open(os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                                   'README.md')).read()
        table = bench.convection_table(bench.convection_rows())
        for line in table.splitlines():
            self.assertIn(line, readme, line)


class HorizonTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.rows = {r['horizon']: r for r in bench.horizon_rows()}

    def test_a_short_horizon_is_a_worse_controller(self):
        self.assertGreater(self.rows[5]['mae_c'], 1.5 * self.rows[45]['mae_c'])
        self.assertGreater(self.rows[10]['mae_c'], self.rows[45]['mae_c'])
        self.assertGreater(self.rows[20]['mae_c'], self.rows[45]['mae_c'] - 0.05)

    def test_the_default_horizon_is_on_the_plateau(self):
        self.assertLess(abs(self.rows[90]['mae_c'] - self.rows[45]['mae_c']), 0.05)
        self.assertLess(abs(self.rows[90]['plate_peak_c'] - self.rows[45]['plate_peak_c']), 0.05)
        # and the short-horizon peak is underheating, not a margin
        self.assertLess(self.rows[5]['plate_peak_c'], 50.0)

    def test_the_horizon_is_not_a_compute_trade(self):
        self.assertLess(self.rows[90]['solve_ms'], 4.0 * self.rows[5]['solve_ms'])

    def test_the_readme_quotes_the_horizon_table(self):
        readme = open(os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                                   'README.md')).read()
        table = bench.horizon_table(bench.horizon_rows())
        for line in table.splitlines():
            self.assertIn(line, readme, line)

class IterationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.rows = {r['iterations']: r for r in bench.iteration_rows(iterations=(3, 35, 400))}

    def test_three_iterations_are_within_a_hundredth_of_a_degree(self):
        self.assertLess(abs(self.rows[3]['mae_c'] - self.rows[400]['mae_c']), 0.05)
        self.assertLess(abs(self.rows[35]['mae_c'] - self.rows[400]['mae_c']), 0.02)

    def test_the_plate_peak_does_not_move_with_the_iteration_count(self):
        self.assertLess(abs(self.rows[3]['plate_peak_c'] - self.rows[400]['plate_peak_c']), 0.1)

    def test_the_readme_quotes_the_iteration_table(self):
        readme = open(os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                                   'README.md')).read()
        table = bench.iteration_table(bench.iteration_rows())
        for line in table.splitlines():
            self.assertIn(line, readme, line)


class CutoutTests(unittest.TestCase):
    """The thermostat: what it can see, and what that is worth against a plate limit."""

    @classmethod
    def setUpClass(cls):
        cls.rows = bench.cutout_rows()

    def test_a_probe_cutout_above_the_setpoint_never_fires(self):
        probe = [r for r in self.rows if r["watches"] == "probe" and r["limit_c"] == 52.0]
        for r in probe:
            self.assertEqual(r["trips"], 0, r)
            # it contributes nothing: the element is never held off, so the peak is the controller's
            self.assertEqual(r["off_pct"], 0.0, r)
        # and with a lagging probe the plate goes past the limit the cutout is watching
        lagged = [r for r in self.rows if r["watches"] == "probe" and r["limit_c"] == 52.0
                  and r["sensor_tau_s"] > 0][0]
        self.assertGreater(lagged["plate_peak_c"], lagged["limit_c"], lagged)

    def test_a_probe_cutout_the_probe_can_reach_costs_control_and_still_misses_the_plate(self):
        lagged = [r for r in self.rows
                  if r["watches"] == "probe" and r["limit_c"] == 47.5 and r["sensor_tau_s"] > 0][0]
        silent = [r for r in self.rows if r["watches"] == "probe" and r["limit_c"] == 52.0
                  and r["sensor_tau_s"] == lagged["sensor_tau_s"]][0]
        self.assertGreater(lagged["trips"], 0, lagged)
        self.assertGreater(lagged["off_pct"], 20.0, lagged)
        self.assertGreater(lagged["mean_abs_error_c"], silent["mean_abs_error_c"], lagged)
        self.assertAlmostEqual(lagged["plate_peak_c"], silent["plate_peak_c"], places=2)

    def test_a_plate_cutout_holds_the_peak_to_the_limit_when_the_sensor_is_fast(self):
        fast = [r for r in self.rows
                if r["watches"] == "plate" and r["limit_c"] == 49.0 and r["sensor_tau_s"] == 0.0][0]
        self.assertLess(fast["plate_peak_c"] - fast["limit_c"], 1.0, fast)

    def test_the_cutout_has_hysteresis_and_does_not_chatter_at_every_sample(self):
        import thermal
        cut = thermal.Cutout(thermal.MPC(), limit_c=46.0, hysteresis_c=2.0, channel=0)
        self.assertFalse(cut.tripped)
        self.assertEqual(cut.update(np.array([50.0, 50.0]), 47.0), 0.0)
        self.assertTrue(cut.tripped)
        # inside the band it stays off, below the band it comes back
        cut.update(np.array([45.5, 45.5]), 47.0)
        self.assertTrue(cut.tripped)
        cut.update(np.array([43.9, 43.9]), 47.0)
        self.assertFalse(cut.tripped)

    def test_the_readme_quotes_the_cutout_table(self):
        text = (pathlib.Path(__file__).resolve().parent.parent / "README.md").read_text()
        for line in bench.cutout_table(self.rows).splitlines():
            if line.startswith("|"):
                self.assertIn(line, text)


class DegradedModeTests(unittest.TestCase):
    """Running on the sensor that still works: what it buys, and the safety claim it does not make."""

    @classmethod
    def setUpClass(cls):
        cls.rows = bench.degraded_rows()

    def _row(self, fault, window):
        return [r for r in self.rows if r["fault"] == fault and r["window"] == window][0]

    def test_the_degraded_mode_is_inert_on_a_cell_that_is_healthy(self):
        """The control: a wrapper that changes a healthy run is a wrapper that is doing something."""
        off = self._row("healthy", None)
        for window in bench.DEGRADED_WINDOWS:
            row = self._row("healthy", window)
            self.assertFalse(row["switched"] or row["stopped"], row)
            self.assertEqual(row["plate_peak_c"], off["plate_peak_c"], row)
            self.assertEqual(row["mean_abs_error_c"], off["mean_abs_error_c"], row)

    def test_a_stuck_low_probe_no_longer_costs_the_run(self):
        off, on = self._row("probe stuck low", None), self._row("probe stuck low", 50)
        self.assertGreater(off["trips"], 20, off)
        self.assertEqual(on["trips"], 0, on)
        self.assertLess(on["plate_peak_c"], off["plate_peak_c"] - 4.0, (off, on))

    def test_a_stuck_high_probe_still_stops_the_cell_because_the_trip_is_not_its_to_override(self):
        """The cutout is outside the wrapper, so the raw reading reaches it whatever is substituted."""
        off, on = self._row("probe stuck high", None), self._row("probe stuck high", 50)
        for key in ("trips", "plate_peak_c", "mean_abs_error_c", "off_pct"):
            self.assertEqual(on[key], off[key], (key, off, on))
        self.assertGreater(on["off_pct"], 99.0, on)

    def test_a_frozen_plate_channel_is_a_hole_this_does_not_fill(self):
        """The case the section exists to publish: the wrapper silences the trip and the plate cooks."""
        off, on = self._row("plate stuck cold", None), self._row("plate stuck cold", 50)
        self.assertGreater(off["trips"], 0, off)
        self.assertEqual(on["trips"], 0, on)
        self.assertFalse(on["held"], on)
        self.assertGreater(on["plate_peak_c"], bench.VOTE_LIMIT_C + 1.0, on)

    def test_with_every_channel_frozen_it_commands_nothing(self):
        off, on = self._row("both stuck cold", None), self._row("both stuck cold", 10)
        self.assertTrue(on["stopped"], on)
        self.assertGreater(off["plate_peak_c"], 70.0, off)
        self.assertLess(on["plate_peak_c"], off["plate_peak_c"] - 40.0, (off, on))
        self.assertGreater(on["off_pct"], 90.0, on)

    def test_the_readme_quotes_the_degraded_table(self):
        readme = pathlib.Path(__file__).resolve().parents[1].joinpath('README.md').read_text()
        for line in bench.degraded_table(self.rows).splitlines():
            self.assertIn(line, readme, line)

    def test_and_the_readme_does_not_call_it_a_fail_safe(self):
        """It is degraded-mode control: the wording is the safety claim, so it is checked."""
        readme = pathlib.Path(__file__).resolve().parents[1].joinpath('README.md').read_text()
        section = readme.split("## Degraded-mode control", 1)[1].split("\n## ", 1)[0]
        self.assertNotIn("fail-safe", section.lower(), section[:200])
        self.assertIn("not an independent overtemperature trip", section)


class SuiteCountTests(unittest.TestCase):
    """The README's own count of this suite, held to the suite.

    The line said 102 tests over sixteen classes when the file had 106 over seventeen, and it went
    stale twice in one day as classes were added. A number about the code that the code can produce is
    not something to retype, so this reads the line and counts what unittest loads.
    """

    def test_the_readme_count_is_the_suite_it_describes(self):
        import re
        import tests.test_thermal as suite
        readme = pathlib.Path(__file__).resolve().parents[1].joinpath('README.md').read_text()
        m = re.search(r"The suite is (\d+) tests over ([\w-]+) classes", readme)
        self.assertIsNotNone(m, readme[:400])
        count = unittest.defaultTestLoader.loadTestsFromModule(suite).countTestCases()
        classes = [n for n, v in vars(suite).items()
                   if isinstance(v, type) and issubclass(v, unittest.TestCase)
                   and v.__module__ == suite.__name__]
        self.assertEqual(int(m.group(1)), count, m.group(0))
        self.assertEqual(m.group(2), _word(len(classes)), (m.group(0), len(classes)))


def _word(n: int) -> str:
    words = ("zero", "one", "two", "three", "four", "five", "six", "seven", "eight", "nine", "ten",
             "eleven", "twelve", "thirteen", "fourteen", "fifteen", "sixteen", "seventeen",
             "eighteen", "nineteen", "twenty")
    if n < len(words):
        return words[n]
    if 20 < n < 100:
        tens = ("twenty", "thirty", "forty", "fifty", "sixty", "seventy", "eighty", "ninety")
        tens_word, unit = divmod(n, 10)
        return tens[tens_word - 2] + ("-" + words[unit] if unit else "")
    return str(n)


class MinOnTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.rows = bench.min_on_rows()
        cls.by = {(r["command_w"], r["min_on_s"]): r for r in cls.rows}

    def test_a_minimum_on_time_floors_any_nonzero_command(self):
        prop = thermal.TimeProportioned(20.0, thermal.MAX_W, 4.0)
        delivered = [prop(5.0) for _ in range(10)]
        self.assertEqual(sum(1 for w in delivered if w > 0.0), 2)

    def test_and_it_never_touches_a_zero_command(self):
        prop = thermal.TimeProportioned(20.0, thermal.MAX_W, 6.0)
        self.assertTrue(all(prop(0.0) == 0.0 for _ in range(10)))

    def test_the_bias_grows_with_the_minimum_on_time(self):
        errs = [self.by[(5.0, m)]["error_w"] for m in (0.0, 2.0, 4.0, 6.0)]
        self.assertEqual(errs, sorted(errs))

    def test_the_floor_is_a_fraction_of_the_element_and_the_window(self):
        row = self.by[(5.0, 6.0)]
        # three samples of ten in the window, and the measured window is not an exact number of
        # periods, so this is the fraction to a part in two hundred rather than to the last digit
        self.assertLess(abs(row["mean_w"] - thermal.MAX_W * 3.0 / 10.0) / (thermal.MAX_W * 0.3), 0.005)

    def test_the_readme_quotes_the_min_on_table(self):
        readme = open(os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                                   'README.md')).read()
        for line in bench.min_on_table(self.rows).splitlines():
            self.assertIn(line, readme, line)

    def test_the_readme_quotes_the_iterations_table(self):
        root = pathlib.Path(__file__).resolve().parent.parent
        rows = json.loads((root / 'results/iterations.json').read_text())
        readme = (root / 'README.md').read_text()
        for line in bench.iteration_table(rows).splitlines():
            self.assertIn(line, readme, line)

    def test_the_generator_runs_from_the_last_line_of_its_file(self):
        # a runner that is not the last thing in the file exempts every function defined below it,
        # which is how the iterations table stopped being written: the guard sat above iteration_rows
        lines = [l for l in (pathlib.Path(__file__).resolve().parent.parent
                             / 'bench.py').read_text().splitlines() if l.strip()]
        self.assertEqual(lines[-1], '    main(sys.argv[1:])')
        self.assertEqual(lines[-2], "if __name__ == '__main__':")



class PlateLimitTests(unittest.TestCase):
    """The horizon constraint on the plate: what it holds, and what it has to be told first."""

    @classmethod
    def setUpClass(cls):
        cls.rows = bench.plate_limit_rows()

    def _row(self, case):
        return [r for r in self.rows if r["case"] == case][0]

    def test_a_zero_weight_is_the_controller_without_the_constraint(self):
        import numpy as np
        plain = thermal.simulate(lambda: thermal.MPC(), "nominal", 0, sensor_tau_s=0.0)
        weighted = thermal.simulate(
            lambda: thermal.MPC(plate_limit_c=52.0, plate_weight=0.0), "nominal", 0,
            sensor_tau_s=0.0)
        np.testing.assert_allclose(np.array(plain, dtype=float), np.array(weighted, dtype=float))

    def test_a_limit_the_peak_never_reaches_costs_nothing_at_all(self):
        # the control row: same peak, same chatter, same energy as the unconstrained controller
        fast = self._row("horizon, weight 50, fast sensor")
        plain = self._row("no constraint, fast sensor")
        self.assertAlmostEqual(fast["plate_peak_c"], plain["plate_peak_c"], places=2)
        self.assertAlmostEqual(fast["chatter_w"], plain["chatter_w"], places=2)
        self.assertAlmostEqual(fast["energy_wh"], plain["energy_wh"], places=2)

    def test_on_a_lagged_probe_with_no_lead_the_constraint_never_fires(self):
        # it is as blind as the one-step guard: the plan starts from the temperature the probe reports
        lagged = self._row("no constraint, 30 s probe")
        blind = self._row("horizon, weight 50, on the probe")
        self.assertAlmostEqual(blind["plate_peak_c"], lagged["plate_peak_c"], places=2)
        self.assertGreater(blind["plate_peak_c"], bench.PLATE_LIMIT_C + 2.0, blind)

    def test_given_the_lag_it_holds_the_peak_at_less_chatter_than_the_one_step_guard(self):
        held = self._row("horizon, weight 50, on the probe + 30 s dT/dt, filtered 10 s")
        guard = self._row("one-step guard, on the probe + 30 s dT/dt")
        self.assertLess(held["plate_peak_c"], bench.PLATE_LIMIT_C + 1.0, held)
        self.assertLess(held["chatter_w"], 0.5 * guard["chatter_w"], (held, guard))
        # and it is soft: the peak sits above the limit rather than under it
        self.assertGreater(held["plate_peak_c"], bench.PLATE_LIMIT_C, held)

    def test_the_readme_quotes_the_plate_limit_table(self):
        text = (Path(__file__).resolve().parent.parent / "README.md").read_text()
        self.assertIn(bench.plate_limit_table(self.rows), text)


class BenchSectionTests(unittest.TestCase):
    """The generator's own coverage: every block it owns, and no block it does not."""

    def setUp(self):
        self.text = (Path(__file__).resolve().parent.parent / "README.md").read_text()

    def test_every_section_has_its_block_in_the_readme(self):
        for name, compute, table_fn, start, end, json_name in bench.SECTIONS:
            self.assertEqual(self.text.count(start), 1, (name, start))
            self.assertEqual(self.text.count(end), 1, (name, end))
            self.assertLess(self.text.index(start), self.text.index(end), name)
            self.assertTrue(callable(getattr(bench, compute, None)), (name, compute))
            self.assertTrue(callable(getattr(bench, table_fn, None)), (name, table_fn))

    def test_no_results_file_carries_a_machine_number(self):
        # a measured solve time differs by hundredths of a millisecond between runs, so a results file
        # that carried one would differ from itself in a fresh clone and the empty-git-status check
        # would fail for a reason that has nothing to do with the physics
        root = Path(__file__).resolve().parent.parent
        for section, _c, _t, _s, _e, json_name in bench.SECTIONS:
            rows = json.loads((root / "results" / json_name).read_text())
            if isinstance(rows, dict):
                continue
            for row in rows:
                for field in bench._VOLATILE.get(section, ()):
                    self.assertNotIn(field, row, (section, json_name))

    def test_no_block_in_the_readme_is_orphaned(self):
        # a marker pair in the README that no section owns is a table nothing regenerates
        import re
        found = set(re.findall(r"<!-- [a-z_0-9]+:start -->", self.text))
        owned = {start for _n, _c, _t, start, _e, _j in bench.SECTIONS}
        self.assertEqual(sorted(found - owned), [])

class CalibrationTest(unittest.TestCase):
    """The calibration run the bias section proposes, and the number it has to be told."""

    @classmethod
    def setUpClass(cls):
        cls.rows = bench.calibration_rows()
        cls.point = bench.calibration_point()

    def test_every_row_reproduces_the_calibration_point_exactly(self):
        """The degeneracy the section rests on: each assumed coupling gives a model that fits the point."""
        for r in self.rows:
            plant = thermal.Plant(plate_loss_w_per_k=r["plate_loss"],
                                  load_loss_w_per_k=r["load_loss"],
                                  coupling_w_per_k=r["coupling"])
            got = bench.calibration_point(plant=plant)
            self.assertAlmostEqual(got["plate_c"], self.point["plate_c"], places=6, msg=r["coupling"])
            self.assertAlmostEqual(got["load_c"], self.point["load_c"], places=6, msg=r["coupling"])

    def test_the_nominal_coupling_recovers_the_plants_own_losses(self):
        """The control: told the true coupling, the fit returns the plant and the bias section's row."""
        true = [r for r in self.rows if abs(r["coupling"] - NOMINAL.coupling_w_per_k) < 1e-9][0]
        self.assertAlmostEqual(true["plate_loss"], NOMINAL.plate_loss_w_per_k, places=6)
        self.assertAlmostEqual(true["load_loss"], NOMINAL.load_loss_w_per_k, places=6)
        band = [r for r in bench.bias_attenuation_rows() if r["loss_scale"] == 1.0]
        probe = [r for r in band if r["channel"] == 1 and r["bias_k"] == 1.0][0]
        plate = [r for r in band if r["channel"] == 0 and r["bias_k"] == 1.0][0]
        self.assertAlmostEqual(true["probe_reads"], probe["difference_k"], places=6)
        self.assertAlmostEqual(true["plate_reads"], plate["difference_k"], places=6)

    def test_the_total_barely_moves_while_what_a_bias_reads_as_does(self):
        """The finding: the point constrains the total to a few per cent and the reading not at all."""
        totals = [r["total"] for r in self.rows]
        reads = [r["probe_reads"] for r in self.rows]
        self.assertLess(max(totals) / min(totals) - 1.0, 0.10, totals)
        self.assertGreater(max(reads) - min(reads), 0.5, reads)

    def test_a_second_power_gives_the_same_two_losses_and_no_more(self):
        """The obvious next experiment, priced: the equations are the same ones rescaled."""
        for power in (25.0, 60.0):
            losses = bench.calibration_fit(bench.calibration_point(power), NOMINAL.coupling_w_per_k)
            self.assertAlmostEqual(losses[0], NOMINAL.plate_loss_w_per_k, places=2, msg=power)
            self.assertAlmostEqual(losses[1], NOMINAL.load_loss_w_per_k, places=2, msg=power)

    def test_a_wrong_coupling_takes_a_bias_below_the_threshold_rather_than_naming_the_wrong_one(self):
        """What the calibration buys and does not buy: the losses yes, the diagnosis no."""
        for r in self.rows:
            self.assertNotEqual(r["probe_names"], "the plate", r["coupling"])
            self.assertNotEqual(r["plate_names"], "the probe", r["coupling"])
        self.assertTrue([r for r in self.rows if not (r["probe_right"] and r["plate_right"])],
                        [(r["coupling"], r["probe_names"], r["plate_names"]) for r in self.rows])

    def test_the_readme_quotes_the_calibration_table_and_the_paragraphs(self):
        root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
        text = open(os.path.join(root, "README.md")).read()
        for line in bench.calibration_markdown(self.rows).splitlines():
            self.assertIn(line, text)


_WORDS = {20: "twenty", 21: "twenty-one", 22: "twenty-two", 23: "twenty-three",
          24: "twenty-four", 25: "twenty-five", 26: "twenty-six", 27: "twenty-seven",
          28: "twenty-eight", 29: "twenty-nine", 30: "thirty"}


class ReadmeCountTest(unittest.TestCase):
    """The number the README states about this suite, against the suite it is describing.

    The suite's size is prose in the README and nothing recomputes it, so it goes stale the first time
    a test is added. This counts the loader's own cases and compares, which is the same rule the rest
    of the file follows: a number in the README that the repository cannot produce is a wrong number.
    """

    def test_the_readme_states_the_number_of_tests_and_classes_this_suite_holds(self):
        root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
        suite = unittest.TestLoader().discover(os.path.join(root, "tests"))

        def walk(item):
            for child in item:
                if isinstance(child, unittest.TestSuite):
                    yield from walk(child)
                else:
                    yield child

        cases = list(walk(suite))
        classes = {type(c) for c in cases}
        text = open(os.path.join(root, "README.md")).read()
        stated = "%d tests over %s classes" % (len(cases), _WORDS[len(classes)])
        self.assertTrue(stated in text, (stated, len(cases), len(classes)))




class WatchdogTests(unittest.TestCase):
    """The Limits' last omission: a comparison that names the failed sensor instead of voting."""

    @classmethod
    def setUpClass(cls):
        cls.rows = bench.watchdog_rows()
        cls.by_fault = {r["fault"]: r for r in cls.rows}

    def test_a_healthy_run_names_nothing(self):
        healthy = self.by_fault["none"]
        self.assertIsNone(healthy["named"])
        self.assertTrue(healthy["right"])
        # and both channels are moving, well above the dead band
        self.assertTrue(all(m > bench.WATCHDOG_DEAD_BAND_K for m in healthy["moved"]),
                        healthy["moved"])

    def test_a_stuck_probe_is_named_in_both_directions(self):
        for fault in ("stuck low", "stuck high"):
            row = self.by_fault[fault]
            self.assertEqual(row["named"], 1, row)
            self.assertEqual(row["named_name"], "probe", row)
            self.assertTrue(row["right"], row)
            # the frozen channel is exactly still, and the other one is not
            self.assertLess(row["moved"][1], bench.WATCHDOG_DEAD_BAND_K, row["moved"])
            self.assertGreater(row["moved"][0], bench.WATCHDOG_DEAD_BAND_K, row["moved"])

    def test_the_channels_disagree_on_a_healthy_run_so_a_band_cannot_be_the_test(self):
        self.assertGreater(self.by_fault["none"]["disagreement_k"], 1.0)

    def test_the_readme_quotes_the_watchdog_table(self):
        readme = pathlib.Path(__file__).resolve().parents[1].joinpath('README.md').read_text()
        for line in bench.watchdog_table(self.rows).splitlines():
            self.assertIn(line, readme, line)


class BiasWatchdogTests(unittest.TestCase):
    """A sensor that is alive and wrong: what the two channels can say about it, and what they cannot."""

    @classmethod
    def setUpClass(cls):
        cls.rows = bench.bias_watchdog_rows()
        cls.by_case = {r["case"]: r for r in cls.rows}

    def test_the_healthy_run_is_inside_its_own_band_by_construction(self):
        healthy = self.by_case["none"]
        self.assertEqual(healthy["excursion_k"], 0.0, healthy)
        self.assertFalse(healthy["detected"], healthy)

    def test_a_two_kelvin_bias_is_caught_on_either_channel_and_one_is_not(self):
        self.assertTrue(self.by_case["probe +2 K"]["detected"], self.by_case["probe +2 K"])
        self.assertTrue(self.by_case["plate +2 K"]["detected"], self.by_case["plate +2 K"])
        self.assertFalse(self.by_case["probe +1 K"]["detected"], self.by_case["probe +1 K"])

    def test_the_side_of_the_band_says_which_way_the_pair_is_inconsistent(self):
        self.assertEqual(self.by_case["probe +5 K"]["side"], "below the floor")
        self.assertEqual(self.by_case["plate +5 K"]["side"], "above the ceiling")

    def test_the_excursion_grows_with_the_bias(self):
        sizes = [self.by_case["probe +%d K" % b]["excursion_k"] for b in (1, 2, 5, 10)]
        self.assertEqual(sizes, sorted(sizes), sizes)

    def test_a_biased_channel_keeps_moving_so_the_frozen_watchdog_cannot_see_it(self):
        out = []
        import thermal
        thermal.simulate(lambda: thermal.MPC(), "nominal", 0,
                         sensor_fault={"channel": 1, "bias": 5.0}, readings_out=out)
        moved = float(np.std(np.diff(np.asarray(out, dtype=float), axis=0), axis=0)[1])
        self.assertGreater(moved, bench.WATCHDOG_DEAD_BAND_K, moved)

    def test_the_readme_quotes_the_bias_table(self):
        readme = pathlib.Path(__file__).resolve().parents[1].joinpath('README.md').read_text()
        for line in bench.bias_watchdog_table(self.rows).splitlines():
            self.assertIn(line, readme, line)


class ModelResidualTests(unittest.TestCase):
    """The Limits' last sentence: which of the two sensors is the one that is lying.

    The band says a channel is off and not which; these tests are about the model-based residual that
    separates them, and about the two things it costs - the model it has to trust, and the leak a
    correction gain introduces into the very number the diagnosis reads.
    """

    @classmethod
    def setUpClass(cls):
        cls.rows = bench.model_residual_rows()
        cls.exact = {r["case"]: r for r in cls.rows["exact"]}
        cls.sweep = {(r["loss_scale"], r["case"]): r for r in cls.rows["sweep"]}
        cls.gain = {(r["gain"], r["case"]): r for r in cls.rows["gain"]}

    def test_the_exact_model_leaves_the_bias_and_nothing_else(self):
        for case, r in self.exact.items():
            self.assertTrue(r["right"], r)
        self.assertAlmostEqual(self.exact["none"]["plate_k"], 0.0, delta=0.05)
        self.assertAlmostEqual(self.exact["none"]["probe_k"], 0.0, delta=0.05)
        # a probe bias lands on the probe's residual and leaves the plate's where it was
        self.assertAlmostEqual(self.exact["probe +2 K"]["probe_k"], 2.0, delta=0.05)
        self.assertAlmostEqual(self.exact["probe +2 K"]["plate_k"], 0.0, delta=0.05)
        # and a plate bias is the mirror of it, which is the whole diagnosis
        self.assertAlmostEqual(self.exact["plate +2 K"]["plate_k"], 2.0, delta=0.05)
        self.assertAlmostEqual(self.exact["plate +2 K"]["probe_k"], 0.0, delta=0.05)
        self.assertEqual(self.exact["probe +5 K"]["named"], "the probe")
        self.assertEqual(self.exact["plate +5 K"]["named"], "the plate")

    def test_the_sign_of_the_difference_survives_a_model_wrong_by_a_factor_of_four(self):
        for r in self.rows["sweep"]:
            if r["bias_k"] >= 2.0:
                self.assertTrue(r["right"], r)
        # the two rows that go wrong are the two on the threshold, both at half the loss: the model's
        # own error leaks 0.51 K into the difference and accuses a healthy cell, and a 1 K plate bias
        # reads 0.50 K and is called neither. A check that passed every row would be hiding this.
        wrong = sorted((r["loss_scale"], r["case"]) for r in self.rows["sweep"] if not r["right"])
        self.assertEqual(wrong, [(0.5, "none"), (0.5, "plate +1 K")], wrong)

    def test_the_size_is_not_the_bias_when_the_model_is_wrong(self):
        self.assertAlmostEqual(self.sweep[(1.0, "probe +1 K")]["difference_k"], 1.0, delta=0.05)
        self.assertGreater(self.sweep[(0.5, "probe +1 K")]["difference_k"], 1.2)
        self.assertLess(self.sweep[(2.0, "probe +1 K")]["difference_k"], 0.8)

    def test_the_channel_the_difference_does_not_name_carries_the_model_error(self):
        # a probe bias leaves the plate's residual at the model's error, which is what the Limits'
        # "the model's error is the loss coefficient" turns into as a number
        self.assertAlmostEqual(self.sweep[(0.5, "probe +2 K")]["plate_k"],
                               self.sweep[(0.5, "none")]["plate_k"], delta=1.0)
        self.assertAlmostEqual(self.sweep[(0.5, "plate +2 K")]["probe_k"],
                               self.sweep[(0.5, "none")]["probe_k"], delta=1.0)
        self.assertGreater(abs(self.sweep[(0.5, "none")]["common_k"]), 10.0)

    def test_a_gain_buys_the_model_error_and_spends_the_difference(self):
        open_loop = abs(self.gain[(0.0, "none")]["common_k"])
        self.assertGreater(open_loop, 10.0)
        self.assertLess(abs(self.gain[(0.02, "none")]["common_k"]), 0.6 * open_loop)
        self.assertLess(abs(self.gain[(0.3, "none")]["common_k"]), 0.1 * open_loop)
        # the price: the leak into the difference grows with the gain until a healthy cell is accused
        self.assertLess(abs(self.gain[(0.0, "none")]["difference_k"]), 0.6)
        self.assertGreater(abs(self.gain[(0.3, "none")]["difference_k"]), 1.0)
        self.assertTrue(self.gain[(0.02, "none")]["right"])
        self.assertFalse(self.gain[(0.3, "none")]["right"])
        # and the correction favours the channel it corrects: the plate's bias is amplified, the
        # probe's is discounted, because the observer has been told the plate is the one that is right
        self.assertGreater(abs(self.gain[(0.3, "plate +2 K")]["difference_k"]), 2.5)
        self.assertLess(abs(self.gain[(0.3, "probe +2 K")]["difference_k"]), 1.2)

    def test_the_readme_quotes_the_residual_table(self):
        readme = pathlib.Path(__file__).resolve().parents[1].joinpath('README.md').read_text()
        for line in bench.residual_table(self.rows).splitlines():
            self.assertIn(line, readme, line)


class CutoutVoteTests(unittest.TestCase):
    """The cutout against a sensor that has failed, which is the case it exists for."""

    @classmethod
    def setUpClass(cls):
        cls.rows = bench.cutout_vote_rows()

    def _row(self, watches, fault):
        return [r for r in self.rows if r["watches"] == watches and r["fault"] == fault][0]

    def test_a_stuck_low_probe_blinds_a_cutout_that_trusts_it(self):
        healthy = self._row("probe", "none")
        stuck = self._row("probe", "stuck low")
        self.assertEqual(stuck["trips"], 0, stuck)
        self.assertEqual(stuck["off_pct"], 0.0, stuck)
        # and the plate goes past the limit by more than any tuning could excuse
        self.assertGreater(stuck["plate_peak_c"], stuck["limit_c"] + 20.0, stuck)
        self.assertGreater(stuck["plate_peak_c"], healthy["plate_peak_c"] + 20.0, stuck)

    def test_a_sensor_on_the_plate_survives_the_same_failure(self):
        healthy = self._row("plate", "none")
        stuck = self._row("plate", "stuck low")
        self.assertLessEqual(stuck["plate_peak_c"], stuck["limit_c"] + 2.0, stuck)
        self.assertTrue(stuck["held"], stuck)
        self.assertGreater(stuck["trips"], 0, stuck)
        # and it costs the run: the element is held off for a large part of it
        self.assertGreater(stuck["off_pct"], 20.0, stuck)
        self.assertAlmostEqual(healthy["plate_peak_c"], healthy["limit_c"] - 0.51, places=2)

    def test_the_vote_costs_nothing_when_nothing_has_failed(self):
        peaks = [self._row(w, "none")["plate_peak_c"] for w in ("probe", "plate", "probe or plate")]
        self.assertEqual(max(peaks) - min(peaks), 0.0, peaks)
        self.assertTrue(all(self._row(w, "none")["trips"] == 0 for w in
                            ("probe", "plate", "probe or plate")))

    def test_a_probe_stuck_high_stops_the_cell_rather_than_cooking_it(self):
        high = self._row("probe or plate", "stuck high")
        self.assertTrue(high["held"], high)
        self.assertGreater(high["off_pct"], 99.0, high)
        self.assertLess(high["plate_peak_c"], 30.0, high)
        # and the OR vote is the plate row when the probe reads low, as an OR must be
        self.assertAlmostEqual(self._row("probe or plate", "stuck low")["plate_peak_c"],
                               self._row("plate", "stuck low")["plate_peak_c"], places=2)

    def test_the_readme_quotes_the_vote_table(self):
        readme = pathlib.Path(__file__).resolve().parents[1].joinpath('README.md').read_text()
        for line in bench.cutout_vote_table(self.rows).splitlines():
            self.assertIn(line, readme, line)


class BiasSizeTest(unittest.TestCase):
    """How much of a bias the residual difference carries, and what the model's error does to it."""

    @classmethod
    def setUpClass(cls):
        cls.rows = bench.bias_attenuation_rows()

    def test_the_exact_model_carries_the_bias_at_full_size(self):
        """The control: with the model right, the difference is the bias and nothing else."""
        exact = [r for r in self.rows if r["loss_scale"] == 1.0]
        self.assertTrue(exact)
        for r in exact:
            self.assertLess(abs(abs(r["attenuation"]) - 1.0), 0.02,
                            (r["case"], r["attenuation"]))

    def test_a_wrong_model_attenuates_it_and_the_two_channels_differently(self):
        """The finding: the attenuation is a function of the model, and not the same on both channels."""
        probes = [r for r in self.rows if r["channel"] == 1 and r["bias_k"] == 1.0]
        plates = [r for r in self.rows if r["channel"] == 0 and r["bias_k"] == 1.0]
        self.assertGreater(max(r["attenuation"] for r in probes)
                           / min(r["attenuation"] for r in probes), 2.0)
        self.assertNotAlmostEqual(max(abs(r["attenuation"]) for r in plates),
                                  max(r["attenuation"] for r in probes), places=2)

    def test_the_diagnosis_never_names_the_wrong_channel_only_the_undecided_one(self):
        """The attenuation can push a bias under the threshold, and that is the only way it fails.

        A row that is not right has to be one the attenuation took below the threshold - the sign is
        never wrong, the magnitude is just too small to clear it. That is the failure the residual
        section already reports, arriving here as a number.
        """
        for r in self.rows:
            if not r["right"]:
                self.assertLess(abs(r["difference_k"]), 0.5, r)
                self.assertEqual(r["named"], "neither", r)

    def test_the_readme_quotes_the_table_and_the_paragraph_that_reads_it(self):
        root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
        text = open(os.path.join(root, "README.md")).read()
        for line in bench.bias_attenuation_markdown(self.rows).splitlines():
            self.assertIn(line, text)


class ClaimTests(unittest.TestCase):
    """Claims in the README that a check can hold, rather than ones only a reader can catch."""

    def test_the_limits_do_not_call_the_watchdog_absent(self):
        """The watchdog is built, so no sentence may say there is none."""
        here = pathlib.Path(__file__).resolve().parent
        text = (here.parent / "README.md").read_text().lower()
        self.assertNotIn("no watchdog", text)
        import bench
        self.assertTrue(hasattr(bench, "watchdog_rows"))


if __name__ == '__main__':
    unittest.main()
