"""Regenerate the simulated trials, figures, and measured README table."""
import json
import math
import sys
from pathlib import Path
from dataclasses import replace
from statistics import mean, stdev

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter
import numpy as np
from functools import lru_cache

import thermal
from thermal import (AMBIENT, CONTROLLERS, DT, GradientPlant, MAX_W, NOMINAL, PIDPlate, Plant,
                    RingPlate,
                     TimeProportioned, metrics, simulate)

ROOT = Path(__file__).resolve().parent
SCENARIOS = ('nominal', 'draft', 'cold load')
SEEDS = range(12)
COLORS = {'PID': '#087a8b', 'LQI': '#bd4c15', 'MPC': '#6943af'}
PROP_START = '<!-- proportion:start -->'
PROP_END = '<!-- proportion:end -->'
PCTRL_START = '<!-- proportion-control:start -->'
PCTRL_END = '<!-- proportion-control:end -->'
NOISE_START = '<!-- noise:start -->'
NOISE_END = '<!-- noise:end -->'
START = '<!-- results:start -->'
END = '<!-- results:end -->'


def measure():
    rows = []
    demo = {}
    for scenario in SCENARIOS:
        for name in CONTROLLERS:
            for seed in SEEDS:
                run = simulate(name, scenario, seed)
                if seed == 0:
                    demo[(scenario, name)] = run
                rows.append(dict(scenario=scenario, controller=name, seed=seed, **metrics(run)))
    return rows, demo


def table(rows):
    out = [START, '| Scenario | Controller | MAE (°C) | Warm-up first entry (s) | Overshoot (°C) | Plate peak (°C) | Energy (Wh) | At either power limit (%) |',
           '| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |']
    for scen in SCENARIOS:
        for name in CONTROLLERS:
            subset = [r for r in rows if r['scenario'] == scen and r['controller'] == name]
            assert len(subset) == len(SEEDS)
            a = [r['mean_abs_error_c'] for r in subset]
            hit = [r['first_within_1c_s'] for r in subset if r['first_within_1c_s'] is not None]
            entry = f'{mean(hit):.0f} ({len(hit)}/{len(subset)})' if hit else 'n/a (0)'
            out.append(f'| {scen} | {name} | {mean(a):.2f} ± {stdev(a):.3f} | {entry} | '
                       + ' | '.join(f'{mean(r[k] for r in subset):.2f}' for k in
                                    ('initial_overshoot_c', 'plate_peak_c', 'heater_wh', 'saturated_pct')) + ' |')
    return '\n'.join([*out, END])


LAG_TAUS = (0.0, 5.0, 15.0, 30.0)
LAG_START = '<!-- lag:start -->'
LAG_END = '<!-- lag:end -->'


def lag_rows():
    """The nominal scenario, all seeds, with the sensor given a response time it did not have."""
    rows = []
    for tau in LAG_TAUS:
        for name in CONTROLLERS:
            for seed in SEEDS:
                run = simulate(name, 'nominal', seed, sensor_tau_s=tau)
                rows.append(dict(tau_s=tau, controller=name, seed=seed, **metrics(run)))
    return rows


def lag_table(rows):
    out = [LAG_START,
           '| Sensor time constant (s) | Controller | MAE (°C) | Overshoot (°C) | '
           'Plate peak (°C) | Energy (Wh) |',
           '| ---: | --- | ---: | ---: | ---: | ---: |']
    for tau in LAG_TAUS:
        for name in CONTROLLERS:
            subset = [r for r in rows if r['tau_s'] == tau and r['controller'] == name]
            assert len(subset) == len(SEEDS)
            out.append('| %g | %s | %.2f ± %.3f | %.2f | %.2f | %.1f |' % (
                tau, name, mean(r['mean_abs_error_c'] for r in subset),
                stdev(r['mean_abs_error_c'] for r in subset),
                mean(r['initial_overshoot_c'] for r in subset),
                mean(r['plate_peak_c'] for r in subset),
                mean(r['heater_wh'] for r in subset)))
    return '\n'.join([*out, LAG_END])


ACT_CONFIGS = ((0.0, 0.0), (5.0, 0.0), (10.0, 0.0), (20.0, 0.0), (0.0, 2.0), (0.0, 4.0))
ALAG_START = '<!-- alag:start -->'
ALAG_END = '<!-- alag:end -->'


def actuator_rows():
    """The nominal scenario, all seeds, with the heater given a response time and a dead time."""
    rows = []
    for tau, delay in ACT_CONFIGS:
        for name in CONTROLLERS:
            for seed in SEEDS:
                run = simulate(name, 'nominal', seed, actuator_tau_s=tau, actuator_delay_s=delay)
                rows.append(dict(tau_s=tau, delay_s=delay, controller=name, seed=seed,
                                 **metrics(run)))
    return rows


def actuator_table(rows):
    out = [ALAG_START,
           '| Heater time constant (s) | Dead time (s) | Controller | MAE (°C) | Overshoot (°C) | '
           'Plate peak (°C) | Energy (Wh) |',
           '| ---: | ---: | --- | ---: | ---: | ---: | ---: |']
    for tau, delay in ACT_CONFIGS:
        for name in CONTROLLERS:
            subset = [r for r in rows if r['tau_s'] == tau and r['delay_s'] == delay
                      and r['controller'] == name]
            assert len(subset) == len(SEEDS)
            out.append('| %g | %g | %s | %.2f ± %.3f | %.2f | %.2f | %.1f |' % (
                tau, delay, name, mean(r['mean_abs_error_c'] for r in subset),
                stdev(r['mean_abs_error_c'] for r in subset),
                mean(r['initial_overshoot_c'] for r in subset),
                mean(r['plate_peak_c'] for r in subset),
                mean(r['heater_wh'] for r in subset)))
    return '\n'.join([*out, ALAG_END])


#: (sensor tau, plate guard, guard lead, guard filter). A lead of zero is a guard on the probe itself;
#: the rows with a lead give it the temperature the probe is heading for, which is the compensation the
#: section on the guard says the repository did not have.
GUARD_CASES = ((0.0, None, 0.0, 0.0), (0.0, 52.0, 0.0, 0.0),
               (30.0, None, 0.0, 0.0), (30.0, 52.0, 0.0, 0.0),
               (30.0, 52.0, 30.0, 0.0), (30.0, 52.0, 30.0, 5.0),
               (30.0, 52.0, 15.0, 5.0), (30.0, 52.0, 60.0, 5.0))
GUARD_START = '<!-- guard:start -->'
GUARD_END = '<!-- guard:end -->'


def actuator_lead_rows(scenario="nominal", seed=0):
    """What pre-shaping the command buys when the heater itself lags, and what it costs.

    The sensor section shows a first-order lag on the measurement can be inverted exactly. The heater's
    lag is the same shape but on the other side of the loop, and this runs the same MPC against a 20 s
    element with the command pre-shaped by the same inverse.
    """
    import numpy as np
    import thermal
    rows = []
    for label, tau, lead in (
            ("no actuator lag", 0.0, 0.0),
            ("20 s actuator lag", 20.0, 0.0),
            ("20 s lag, command lead 20 s", 20.0, 20.0),
            ("20 s lag, command lead 40 s", 20.0, 40.0)):
        trace = thermal.simulate(lambda: thermal.MPC(), scenario, seed, actuator_tau_s=tau,
                                 command_lead_tau_s=lead)
        m = thermal.metrics(trace)
        watts = np.array([row[4] for row in trace], dtype=float)
        rows.append({"case": label, "peak_c": m["plate_peak_c"],
                     "overshoot_c": m["initial_overshoot_c"],
                     "chatter_w": float(np.sqrt((np.diff(watts) ** 2).mean()))})
    return rows


def noise_rows(levels=(0.05, 0.15, 0.30, 0.60), controllers=('PID', 'MPC'), seeds=(0, 1, 2)):
    """The reading noise every other table fixes at 0.15 K, swept.

    The Limits open with "one plant model, controller tuning, and disturbance set", and the noise is
    part of that set without being named. It matters more than the other omissions because it is what
    a derivative amplifies: the lead compensator's chatter and the MPC's estimate both ride on it.
    Three seeds per cell, because the noise is drawn per run and one seed would be a coin toss.
    """
    import numpy as np
    import thermal
    rows = []
    for level in levels:
        for name in controllers:
            mae, over, chat = [], [], []
            for seed in seeds:
                trace = thermal.simulate(name, "nominal", seed, sensor_noise_k=level)
                m = thermal.metrics(trace)
                watts = np.array([row[4] for row in trace], dtype=float)
                mae.append(m["mean_abs_error_c"])
                over.append(m["initial_overshoot_c"])
                chat.append(float(np.sqrt((np.diff(watts) ** 2).mean())))
            rows.append({"noise_k": level, "controller": name,
                         "mae_c": float(np.mean(mae)), "overshoot_c": float(np.mean(over)),
                         "chatter_w": float(np.mean(chat))})
    return rows


def noise_table(rows):
    lines = [NOISE_START,
             "| sensor noise | controller | mean abs error | overshoot | heater chatter |",
             "| ---: | :--- | ---: | ---: | ---: |"]
    for r in rows:
        lines.append("| %.2f K | %s | %.3f C | %.2f C | %.2f W |" % (
            r["noise_k"], r["controller"], r["mae_c"], r["overshoot_c"], r["chatter_w"]))
    lines.append(NOISE_END)
    return "\n".join(lines)


def actuator_lead_markdown(rows):
    lines = ["| case | plate peak | overshoot | heater chatter |",
             "| --- | ---: | ---: | ---: |"]
    for r in rows:
        lines.append("| %s | %.2f C | %.2f C | %.2f W |" % (
            r["case"], r["peak_c"], r["overshoot_c"], r["chatter_w"]))
    return "\n".join(lines)


def lead_rows(scenario="nominal", seed=0):
    """What compensating the probe's lag buys, and what it costs in heater chatter.

    The sensor section measures what a 30 s probe costs and the Limits say nothing compensates for it.
    This runs the same controller four ways: against a fast sensor, against a lagged one, and against a
    lagged one through a lead compensator - the exact inverse of a first-order lag - raw and filtered.
    """
    import numpy as np
    import thermal
    cases = [
        ("fast sensor, no compensation", lambda: thermal.MPC(), 0.0),
        ("30 s probe, no compensation", lambda: thermal.MPC(), 30.0),
        ("30 s probe, lead", lambda: thermal.LeadCompensated(thermal.MPC(), 30.0), 30.0),
        ("30 s probe, lead and a 10 s filter",
         lambda: thermal.LeadCompensated(thermal.MPC(), 30.0, 10.0), 30.0),
        ("30 s probe, lead with the wrong tau (15 s)",
         lambda: thermal.LeadCompensated(thermal.MPC(), 15.0), 30.0),
    ]
    rows = []
    for label, factory, tau in cases:
        trace = thermal.simulate(factory, scenario, seed, sensor_tau_s=tau)
        m = thermal.metrics(trace)
        watts = np.array([row[4] for row in trace], dtype=float)
        steps = np.abs(np.diff(watts))
        rows.append({"case": label, "peak_c": m["plate_peak_c"],
                     "overshoot_c": m["initial_overshoot_c"],
                     "chatter_w": float(np.sqrt((steps ** 2).mean()))})
    return rows


def lead_markdown(rows):
    lines = ["| case | plate peak | overshoot | heater chatter |",
             "| --- | ---: | ---: | ---: |"]
    for r in rows:
        lines.append("| %s | %.2f C | %.2f C | %.2f W |" % (
            r["case"], r["peak_c"], r["overshoot_c"], r["chatter_w"]))
    return "\n".join(lines)


def guard_rows(seeds=range(6)):
    """MPC with and without a plate-temperature guard, on the probe and on the probe's own lead.

    The last four rows are the compensation the section on the guard says was missing: the guard is
    given ``T + tau dT/dt`` instead of ``T``, at the true lag and at half and twice it. A lead on a
    noisy reading amplifies the noise by the lag it multiplies, so the filtered derivative is a row of
    its own.
    """
    from thermal import MPC
    rows = []
    for tau, guard, lead, filt in GUARD_CASES:
        ms, chats = [], []
        for seed in seeds:
            run = simulate(lambda: MPC(plate_guard_c=guard, guard_lead_s=lead, guard_filter_s=filt),
                           'nominal', seed, sensor_tau_s=tau)
            ms.append(metrics(run))
            watts = np.array([row[4] for row in run], dtype=float)
            chats.append(float(np.sqrt((np.diff(watts) ** 2).mean())))
        rows.append({"sensor_tau_s": tau, "guard_c": guard, "guard_lead_s": lead,
                     "guard_filter_s": filt,
                     "plate_peak_c": mean(m["plate_peak_c"] for m in ms),
                     "overshoot_c": mean(m["initial_overshoot_c"] for m in ms),
                     "entry_s": mean(m["first_within_1c_s"] for m in ms),
                     "energy_wh": mean(m["heater_wh"] for m in ms),
                     "chatter_w": mean(chats)})
    return rows


LIMIT_START = '<!-- plate_limit:start -->'
LIMIT_END = '<!-- plate_limit:end -->'

#: the plate limit every row is held to, and the weights swept for the horizon constraint
PLATE_LIMIT_C = 52.0

LIMIT_CASES = (
    ("no constraint, fast sensor", 0.0, {}),
    ("no constraint, 30 s probe", 30.0, {}),
    ("one-step guard, on the probe", 30.0, {"plate_guard_c": PLATE_LIMIT_C}),
    ("one-step guard, on the probe + 30 s dT/dt", 30.0,
     {"plate_guard_c": PLATE_LIMIT_C, "guard_lead_s": 30.0}),
    ("horizon, weight 50, on the probe", 30.0,
     {"plate_limit_c": PLATE_LIMIT_C, "plate_weight": 50.0}),
    ("horizon, weight 5, on the probe + 30 s dT/dt", 30.0,
     {"plate_limit_c": PLATE_LIMIT_C, "plate_weight": 5.0, "limit_lead_s": 30.0}),
    ("horizon, weight 50, on the probe + 30 s dT/dt", 30.0,
     {"plate_limit_c": PLATE_LIMIT_C, "plate_weight": 50.0, "limit_lead_s": 30.0}),
    ("horizon, weight 50, on the probe + 30 s dT/dt, filtered 10 s", 30.0,
     {"plate_limit_c": PLATE_LIMIT_C, "plate_weight": 50.0, "limit_lead_s": 30.0,
      "limit_filter_s": 10.0}),
    ("horizon, weight 50, fast sensor", 0.0,
     {"plate_limit_c": PLATE_LIMIT_C, "plate_weight": 50.0}),
)


def plate_limit_rows(seeds=range(6)):
    """A soft constraint on the plate temperature over the horizon, against the one-step guard.

    The Limits say the MPC "constrains heater power, not plate temperature; the plate peak in the
    tables is a measurement, not a guaranteed bound". The guard section put a one-step cap on the
    command; this is the constraint the solve itself carries, every predicted step above the limit
    penalised by its square. The rows are the two things a constraint like that depends on: the state
    it starts from, and the weight. On a lagged probe with no lead the constraint never fires - the
    plan believes the plate is where the probe says - which is the same blindness the one-step guard
    has, and the reason the lead rows exist.
    """
    from thermal import MPC
    rows = []
    for label, tau, kwargs in LIMIT_CASES:
        ms, chats = [], []
        for seed in seeds:
            run = simulate(lambda: MPC(**kwargs), 'nominal', seed, sensor_tau_s=tau)
            ms.append(metrics(run))
            watts = np.array([row[4] for row in run], dtype=float)
            chats.append(float(np.sqrt((np.diff(watts) ** 2).mean())))
        rows.append({"case": label, "sensor_tau_s": tau,
                     "plate_peak_c": mean(m["plate_peak_c"] for m in ms),
                     "overshoot_c": mean(m["initial_overshoot_c"] for m in ms),
                     "entry_s": mean(m["first_within_1c_s"] for m in ms),
                     "energy_wh": mean(m["heater_wh"] for m in ms),
                     "chatter_w": mean(chats)})
    return rows


def plate_limit_table(rows):
    out = [LIMIT_START,
           '| constraint | sensor time constant (s) | plate peak (°C) | overshoot (°C) |'
           ' entry (s) | energy (Wh) | heater chatter (W) |',
           '| --- | ---: | ---: | ---: | ---: | ---: | ---: |']
    for r in rows:
        out.append('| %s | %g | %.2f | %.2f | %.0f | %.1f | %.2f |' % (
            r["case"], r["sensor_tau_s"], r["plate_peak_c"], r["overshoot_c"], r["entry_s"],
            r["energy_wh"], r["chatter_w"]))
    out.append(LIMIT_END)
    return "\n".join(out)


def guard_on(r):
    """What the guard acts on, as the table says it."""
    if not r["guard_lead_s"]:
        return "the probe"
    out = "probe + %g s dT/dt" % r["guard_lead_s"]
    if r["guard_filter_s"]:
        out += ", filtered %g s" % r["guard_filter_s"]
    return out


def guard_table(rows):
    out = [GUARD_START,
           '| sensor time constant (s) | plate guard | the guard acts on | plate peak (°C) |'
           ' overshoot (°C) | entry (s) | energy (Wh) | heater chatter (W) |',
           '| ---: | --- | --- | ---: | ---: | ---: | ---: | ---: |']
    for r in rows:
        out.append('| %g | %s | %s | %.2f | %.2f | %.0f | %.1f | %.2f |' % (
            r["sensor_tau_s"], "none" if r["guard_c"] is None else "%.1f C" % r["guard_c"],
            guard_on(r), r["plate_peak_c"], r["overshoot_c"], r["entry_s"], r["energy_wh"],
            r["chatter_w"]))
    return '\n'.join([*out, GUARD_END])


GRADIENT_GS = (6.0, 12.0, 25.0)
GEOM_START = '<!-- gradient_geometry:start -->'
GEOM_END = '<!-- gradient_geometry:end -->'
#: the plates to derive the core-to-edge conductance for: (label, k, thickness)
GEOMETRY_PLATES = (
    ('aluminium, 2 mm', thermal.ALUMINIUM_K_W_PER_MK, 0.002),
    ('aluminium, 3 mm', thermal.ALUMINIUM_K_W_PER_MK, 0.003),
    ('aluminium, 5 mm', thermal.ALUMINIUM_K_W_PER_MK, 0.005),
    ('steel, 3 mm', thermal.STEEL_K_W_PER_MK, 0.003),
)
GRAD_START = '<!-- gradient:start -->'
GRAD_END = '<!-- gradient:end -->'


def gradient_rows(setpoint_c=47.0):
    """The same design power into a plate that has a gradient, against the lumped model's answer.

    The lumped plant's design power for a setpoint is what every controller in this package is tuned
    against, so the honest question is what that power does when the plate can hold a gradient: the
    plate's loss is at its rim, and a rim behind a conducting path is a longer way out for the heat.
    """
    eq, power = NOMINAL.equilibrium(setpoint_c)
    lumped_plate = eq[0] + AMBIENT
    rows = []
    for g in GRADIENT_GS:
        core, edge, load = GradientPlant(core_to_edge_w_per_k=g).settle(power)
        rows.append({"core_to_edge_w_per_k": g, "power_w": power,
                     "core_c": core, "edge_c": edge, "load_c": load,
                     "split_k": core - edge, "lumped_plate_c": lumped_plate,
                     "lumped_load_c": eq[1] + AMBIENT,
                     "load_error_k": load - (eq[1] + AMBIENT)})
    return rows


RING_START = '<!-- rings:start -->'
RING_END = '<!-- rings:end -->'


def ring_convergence_rows(rings=(2, 3, 4, 6, 12), setpoint_c=47.0):
    """The gradient the split can hold, against the same plate cut into more rings.

    The gradient section puts the plate into a core and an edge and reports what the gradient is worth.
    Two nodes is a choice, so this cuts the same plate into equal-area rings and asks the question the
    split cannot answer about itself: is two enough. Ring 2 with the loss on the rim is the split's own
    equations, which is the check that the two models are the same physics cut two ways.
    """
    eq, power = NOMINAL.equilibrium(setpoint_c)
    lumped_load = eq[1] + AMBIENT
    rows = []
    for n in rings:
        x = RingPlate(rings=n, loss_at="rim" if n == 2 else "area").settle(power)
        rows.append({"rings": n, "power_w": power, "core_c": float(x[0]),
                     "rim_c": float(x[-2]), "load_c": float(x[-1]),
                     "lumped_load_c": lumped_load,
                     "load_error_k": float(x[-1]) - lumped_load,
                     "core_rim_k": float(x[0]) - float(x[-2])})
    return rows


def ring_convergence_markdown(rows) -> str:
    out = [RING_START,
           "| plate rings | heater ring | rim | load | load against the lumped model | ring to rim |",
           "| ---: | ---: | ---: | ---: | ---: | ---: |"]
    for r in rows:
        out.append("| %d | %.2f C | %.2f C | %.2f C | %+.2f K | %.2f K |" % (
            r["rings"], r["core_c"], r["rim_c"], r["load_c"], r["load_error_k"], r["core_rim_k"]))
    out.append(RING_END)
    return "\n".join(out)


def geometry_rows(setpoint_c=47.0):
    """The conductance the sweep above assumes, derived from the plate's material and thickness.

    ``GradientPlant`` takes the core-to-edge conductance as a number, and the gradient section swept
    three of them because nothing there measured one. A plate of a given material and thickness has
    only one: radial conduction through the shell between the core and the rim is
    ``2 pi k t / ln(r_o / r_c)``, and with the split taken as a fraction of the plate's area the
    radius cancels, leaving ``24.6 k t``. These rows are that number for the plates a cell like this
    is actually made of, and what each does to the load at the design power.
    """
    eq, power = NOMINAL.equilibrium(setpoint_c)
    lumped_load = eq[1] + AMBIENT
    rows = []
    for label, k, t in GEOMETRY_PLATES:
        g = thermal.plate_conduction_w_per_k(k, t)
        core, edge, load = GradientPlant(core_to_edge_w_per_k=g).settle(power)
        rows.append({"plate": label, "k_w_per_mk": k, "thickness_m": t,
                     "core_to_edge_w_per_k": g, "power_w": power, "core_c": core,
                     "edge_c": edge, "load_c": load, "split_k": core - edge,
                     "lumped_load_c": lumped_load, "load_error_k": load - lumped_load})
    return rows


CUT_START = '<!-- cut:start -->'
CUT_END = '<!-- cut:end -->'
#: where the plate is cut between the core and the rim, as a fraction of its area
CUT_FRACTIONS = (0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9)


def cut_rows(fractions=CUT_FRACTIONS, setpoint_c=47.0):
    """Where the plate is cut, with the conductance derived at each cut instead of fixed at 0.6.

    The geometry table above derives the core-to-edge conductance at one cut - 0.6 of the plate's
    area, which is the split the rest of the repository assumes - and reports +1.2 K at the load.
    But the cut is a choice, and the conductance follows it: ``24.6 k t`` is that formula at 0.6 and
    at no other fraction. So the question the table above cannot answer is how much of that kelvin
    is the plate and how much is where somebody put the boundary. Each row moves the cut, derives
    the conductance there, and splits the capacitance to match.

    A cut far enough out is not integrable by this model at its own fixed step: the rim's
    capacitance shrinks while the conductance it carries grows, so the explicit Euler step diverges.
    Those rows are reported as such rather than dropped, and the row carries the step gain of the
    linearised plant - ``max |1 + DT * lambda|`` over the three states - so the row where it crosses
    one is the row where the numbers stop existing rather than a row that was quietly left out.
    """
    eq, power = NOMINAL.equilibrium(setpoint_c)
    lumped_load = eq[1] + AMBIENT
    b = NOMINAL
    rows = []
    for f in fractions:
        g = thermal.plate_conduction_w_per_k(thermal.ALUMINIUM_K_W_PER_MK, 0.003, f)
        cap_core = b.plate_j_per_k * f
        cap_edge = b.plate_j_per_k * (1.0 - f)
        jac = np.array([
            [-(g + b.coupling_w_per_k) / cap_core, g / cap_core, b.coupling_w_per_k / cap_core],
            [g / cap_edge, -(g + b.plate_loss_w_per_k) / cap_edge, 0.0],
            [b.coupling_w_per_k / b.load_j_per_k, 0.0,
             -(b.coupling_w_per_k + b.load_loss_w_per_k) / b.load_j_per_k]])
        gain = float(np.max(np.abs(1.0 + DT * np.linalg.eigvals(jac))))
        with np.errstate(over='ignore', invalid='ignore'):
            core, edge, load = GradientPlant(core_fraction=f, core_to_edge_w_per_k=g).settle(power)
        ok = bool(np.isfinite([core, edge, load]).all())
        rows.append({'core_fraction': f, 'core_to_edge_w_per_k': g,
                     'cap_edge_j_per_k': cap_edge, 'step_gain': gain, 'power_w': power,
                     'core_c': float(core) if ok else None,
                     'edge_c': float(edge) if ok else None,
                     'load_c': float(load) if ok else None,
                     'split_k': float(core - edge) if ok else None,
                     'load_error_k': float(load - lumped_load) if ok else None})
    return rows


def cut_table(rows):
    out = [CUT_START,
           '| core fraction of the plate | core to edge (W/K) | rim capacitance | step gain |'
           ' core | edge | load | load error |',
           '| ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |']
    for r in rows:
        if r['load_error_k'] is None:
            out.append('| %.2f | %.1f | %.0f J/K | %.2f | not integrable | not integrable |'
                       ' not integrable | - |' % (
                           r['core_fraction'], r['core_to_edge_w_per_k'], r['cap_edge_j_per_k'],
                           r['step_gain']))
        else:
            out.append('| %.2f | %.1f | %.0f J/K | %.2f | %.1f C | %.1f C | %.1f C | %+.2f K |' % (
                r['core_fraction'], r['core_to_edge_w_per_k'], r['cap_edge_j_per_k'],
                r['step_gain'], r['core_c'], r['edge_c'], r['load_c'], r['load_error_k']))
    out.append(CUT_END)
    return '\n'.join(out)


def geometry_table(rows):
    out = [GEOM_START,
           '| plate | k (W/m K) | thickness | core to edge (W/K) | core | edge | load |'
           ' core to edge split | load error |',
           '| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |']
    for r in rows:
        out.append('| %s | %.0f | %.0f mm | %.1f | %.1f C | %.1f C | %.1f C | %.1f K | %+.1f K |' % (
            r["plate"], r["k_w_per_mk"], 1000.0 * r["thickness_m"],
            r["core_to_edge_w_per_k"], r["core_c"], r["edge_c"], r["load_c"],
            r["split_k"], r["load_error_k"]))
    return '\n'.join([*out, GEOM_END])


def gradient_table(rows):
    out = [GRAD_START,
           '| core to edge (W/K) | design power | core | edge | load | core to edge split |'
           ' lumped model load | load error |',
           '| ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |']
    for r in rows:
        out.append('| %g | %.1f W | %.1f C | %.1f C | %.1f C | %.1f K | %.1f C | %+.1f K |' % (
            r["core_to_edge_w_per_k"], r["power_w"], r["core_c"], r["edge_c"], r["load_c"],
            r["split_k"], r["lumped_load_c"], r["load_error_k"]))
    return '\n'.join([*out, GRAD_END])


def proportion_rows(periods=(0.0, 4.0, 10.0, 20.0), command_w=45.8, settle_s=1200.0,
                    window_s=600.0):
    """What a duty-cycled heater does, open loop first: a constant command, a switch, and the ripple.

    Open loop is the physics: the same mean power delivered in bursts, and the plate's own capacity
    turning each burst into a temperature swing. The closed-loop rows after it are the consequence -
    whether a controller that sees the swing twice a window does better or worse than one that does
    not.
    """
    rows = []
    for period in periods:
        prop = TimeProportioned(period, MAX_W)
        plant = Plant()
        x = np.array([AMBIENT, AMBIENT])
        t = 0.0
        plate, load, watts = [], [], []
        while t < settle_s + window_s:
            w = prop(command_w)
            x = plant.step(x, w, AMBIENT)
            t += DT
            if t >= settle_s:
                plate.append(x[0])
                load.append(x[1])
                watts.append(w)
        mean_w = float(np.mean(watts))
        # the swing a burst should produce: (on power - mean) times the on time over the capacity
        frac = command_w / MAX_W
        on_s = frac * period
        predicted = (MAX_W - mean_w) * on_s / plant.plate_j_per_k if period > 0 else 0.0
        rows.append({"period_s": period, "samples": prop.samples,
                     "quantization_w": prop.quantization_w(), "mean_w": mean_w,
                     "mean_error_w": mean_w - command_w,
                     "plate_ripple_k": float(np.max(plate) - np.min(plate)),
                     "load_ripple_k": float(np.max(load) - np.min(load)),
                     "predicted_plate_ripple_k": predicted,
                     "delivered_w": command_w})
    return rows


def proportion_table(rows):
    lines = [PROP_START,
             "| Window (s) | Power step (W) | Mean power (W) | Plate swing (K) | Load swing (K)"
             " | Swing from the burst (K) |",
             "| ---: | ---: | ---: | ---: | ---: | ---: |"]
    for r in rows:
        lines.append("| %s | %.1f | %.2f | %.2f | %.2f | %.2f |"
                     % ("off" if r["period_s"] == 0 else "%.0f" % r["period_s"],
                        r["quantization_w"], r["mean_w"], r["plate_ripple_k"],
                        r["load_ripple_k"], r["predicted_plate_ripple_k"]))
    return "\n".join([*lines, PROP_END])


MINON_START = '<!-- minon:start -->'
MINON_END = '<!-- minon:end -->'


def min_on_rows(period_s=20.0, min_on_s=(0.0, 2.0, 4.0, 6.0),
                commands=(5.0, 10.0, 20.0), settle_s=1200.0, window_s=600.0):
    """What a switch's minimum on-time costs, which is a bias rather than a ripple.

    The window section above prices the duty cycle with a switch that can be on for any number of
    samples. A relay cannot: it needs tens of milliseconds to close and a triac needs a fraction of a
    mains cycle, so a command that asks for less than that is delivered as the shortest on-time the
    device has. The mean power is then wrong by the difference, and it is wrong in one direction -
    every small command is delivered too high - which is a bias an integrator has to absorb and a
    plate that overshoots.
    """
    rows = []
    for command in commands:
        for min_on in min_on_s:
            prop = TimeProportioned(period_s, MAX_W, min_on)
            plant = Plant()
            x = np.array([AMBIENT, AMBIENT])
            t = 0.0
            plate, watts = [], []
            while t < settle_s + window_s:
                w = prop(command)
                x = plant.step(x, w, AMBIENT)
                t += DT
                if t >= settle_s:
                    plate.append(x[0])
                    watts.append(w)
            mean_w = float(np.mean(watts))
            asked = min(1.0, command / MAX_W) * prop.samples
            on_samples = max(int(round(asked)), int(math.ceil(min_on / DT)) if min_on > 0 else 0)
            rows.append({"command_w": command, "min_on_s": min_on,
                         "samples_asked": asked,
                         "samples_forced": min(on_samples, prop.samples),
                         "mean_w": mean_w, "error_w": mean_w - command,
                         "error_pct": 100.0 * (mean_w - command) / command,
                         "plate_ripple_k": float(np.max(plate) - np.min(plate))})
    return rows


def min_on_table(rows):
    lines = [MINON_START,
             "| Command (W) | Minimum on-time (s) | Samples asked | Samples delivered"
             " | Mean power (W) | Error (W) | Error | Plate swing (K) |",
             "| ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |"]
    for r in rows:
        lines.append("| %.1f | %.2f | %.2f | %d | %.2f | %+.2f | %+.1f%% | %.2f |" % (
            r["command_w"], r["min_on_s"], r["samples_asked"], r["samples_forced"],
            r["mean_w"], r["error_w"], r["error_pct"], r["plate_ripple_k"]))
    return "\n".join([*lines, MINON_END])


def proportion_control_rows(periods=(0.0, 4.0, 10.0), seeds=range(6), scenario="nominal",
                            controllers=("PID", "LQI", "MPC")):
    """The same switch with the loops closed: what a controller can and cannot do about a burst.

    All three controllers, because the tables above are a ranking and a switch is the kind of thing
    that moves one: the spread of the seeds is carried beside each mean so a gap between two
    controllers can be read against the noise it has to clear, rather than taken on trust.
    """
    rows = []
    for period in periods:
        for name in controllers:
            maes, whs, ripples = [], [], []
            for seed in seeds:
                run = simulate(name, scenario, seed, proportion_period_s=period)
                t, load, watts = run[:, 0], run[:, 3], run[:, 4]
                m = metrics(run)
                maes.append(m["mean_abs_error_c"])
                whs.append(m["heater_wh"])
                steady = (t >= 350) & (t <= 430)
                ripples.append(float(np.max(load[steady]) - np.min(load[steady])))
            rows.append({"period_s": period, "controller": name,
                         "mean_abs_error_c": mean(maes), "mae_min": float(np.min(maes)),
                         "mae_max": float(np.max(maes)),
                         "heater_wh": mean(whs), "load_ripple_k": mean(ripples),
                         "ripple_max": float(np.max(ripples)), "seeds": len(maes)})
    return rows


def proportion_control_table(rows):
    lines = [PCTRL_START,
             "| Window (s) | Controller | Mean absolute error (K) | Seed spread (K) | Heater energy (Wh)"
             " | Load swing at setpoint (K) |",
             "| ---: | --- | ---: | ---: | ---: | ---: |"]
    for r in rows:
        lines.append("| %s | %s | %.3f | %.3f to %.3f | %.2f | %.2f |"
                     % ("off" if r["period_s"] == 0 else "%.0f" % r["period_s"],
                        r["controller"], r["mean_abs_error_c"], r["mae_min"], r["mae_max"],
                        r["heater_wh"], r["load_ripple_k"]))
    return "\n".join([*lines, PCTRL_END])


def model_mismatch_rows(scales=(0.5, 0.7, 1.0, 1.4, 2.0), loss_scales=(1.0, 1.5),
                        seeds=range(6), scenario="nominal"):
    """Whether the gap to MPC is the law, or the model the law is handed.

    The plate-channel section concluded that the gap between MPC and the rest is the law rather than
    the information, because giving PID the second sensor bought half the overshoot and nothing of
    the tracking error. That is a statement about information and it leaves the other thing MPC has
    and PID does not: an internal model. PID and LQI are model-free - they never ask what the plant
    is - so an MPC with the wrong plant is the fair version of the comparison, and this runs it.

    The plant the controllers face is always ``NOMINAL``. Only the model inside the MPC changes: its
    two capacitances are scaled by ``scale``, which is the mistake a commissioning engineer makes by
    not weighing the load. At 1.0x it is the model every other table uses.
    """
    rows = []
    variants = [('PID', CONTROLLERS['PID']), ('LQI', CONTROLLERS['LQI'])]
    for s in scales:
        for l in loss_scales:
            if s != 1.0 and l != 1.0:
                continue          # the two axes are separate: one capacitance error, one loss error
            model = replace(NOMINAL, plate_j_per_k=NOMINAL.plate_j_per_k * s,
                            load_j_per_k=NOMINAL.load_j_per_k * s,
                            plate_loss_w_per_k=NOMINAL.plate_loss_w_per_k * l,
                            load_loss_w_per_k=NOMINAL.load_loss_w_per_k * l)
            label = ("MPC, model %.1fx" % s) if l == 1.0 else ("MPC, loss %.1fx" % l)
            variants.append((label, (lambda m=model: thermal.MPC(plant=m))))
    for label, factory in variants:
        mae, overs, plate_peak, wh = [], [], [], []
        for sc in SCENARIOS:
            for seed in seeds:
                m = metrics(simulate(factory, sc, seed))
                mae.append(m['mean_abs_error_c'])
                overs.append(m['initial_overshoot_c'])
                plate_peak.append(m['plate_peak_c'])
                wh.append(m['heater_wh'])
        rows.append({'controller': label, 'mae_c': mean(mae), 'overshoot_c': mean(overs),
                     'plate_peak_c': max(plate_peak), 'energy_wh': mean(wh)})
    return rows


def model_mismatch_table(rows):
    lines = ["| controller | mean abs error | overshoot | plate peak | energy |",
             "| --- | ---: | ---: | ---: | ---: |"]
    for r in rows:
        lines.append("| %s | %.2f C | %.2f C | %.2f C | %.1f Wh |" % (
            r['controller'], r['mae_c'], r['overshoot_c'], r['plate_peak_c'], r['energy_wh']))
    return "\n".join(lines)


def style(ax):
    ax.grid(alpha=.2)
    ax.spines[['top', 'right']].set_visible(False)


def plots(demo):
    fig, ax = plt.subplots(2, 3, figsize=(12, 5.2), sharex=True, sharey='row', layout='constrained')
    for i, scenario in enumerate(SCENARIOS):
        run = demo[(scenario, 'PID')]
        ax[0, i].plot(run[:, 0], run[:, 1], 'k--', lw=1, label='setpoint')
        for name in CONTROLLERS:
            run = demo[(scenario, name)]
            ax[0, i].plot(run[:, 0], run[:, 3], label=name, color=COLORS[name])
            ax[1, i].plot(run[:, 0], run[:, 4], color=COLORS[name], lw=1)
        if scenario == 'draft':
            for p in ax[:, i]:
                p.axvspan(450, 900, color='#bbc8d2', alpha=.3)
        if scenario == 'cold load':
            for p in ax[:, i]:
                p.axvspan(470, 530, color='#bbc8d2', alpha=.5)
        ax[0, i].set_title(scenario.capitalize())
        ax[1, i].set_xlabel('Time (s)')
        ax[1, i].set_ylim(-4, MAX_W + 5)
        for p in ax[:, i]:
            style(p)
    ax[0, 0].set_ylabel('Load temperature (°C)')
    ax[1, 0].set_ylabel('Heater power (W)')
    ax[0, 0].legend(loc='lower right', ncols=2, fontsize=8)
    fig.suptitle('One paired simulation per condition | fixed noise seed 0')
    fig.savefig(ROOT / 'figures/response.png', dpi=150)
    plt.close(fig)


def animate(demo):
    scenario = 'cold load'
    fig, ax = plt.subplots(figsize=(6.1, 3.4), layout='constrained')
    run = demo[(scenario, 'PID')]
    ax.plot(run[:, 0], run[:, 1], 'k--', lw=1.1, label='setpoint')
    ax.axvspan(470, 530, color='#bbc8d2', alpha=.5, label='heat extraction')
    curves = {name: ax.plot([], [], color=COLORS[name], label=name)[0] for name in CONTROLLERS}
    ax.legend(loc='lower right', ncols=2, fontsize=8)
    ax.set(xlim=(0, 900), ylim=(21, 50), xlabel='Simulation time (s)', ylabel='Load temperature (°C)',
           title='Heavier load and a temporary heat draw')
    style(ax)
    times = np.linspace(1, len(run), 65).astype(int)

    def frame(n):
        for name, line in curves.items():
            values = demo[(scenario, name)][:n]
            line.set_data(values[:, 0], values[:, 3])
        return list(curves.values())

    movie = FuncAnimation(fig, frame, frames=times, blit=False, repeat=False)
    movie.save(ROOT / 'figures/cold_load.gif', writer=PillowWriter(fps=9), dpi=95)
    plt.close(fig)


PLATE_START = '<!-- plate-channel:start -->'
PLATE_END = '<!-- plate-channel:end -->'
#: plate-channel gains the comparison runs PID at, on top of its load-channel law
PLATE_GAINS = (0.0, 1.0, 2.0, 4.0, 8.0)


def plate_channel_rows():
    """What the second sensor is worth, by giving PID the channel the two-state controllers get.

    The Limits say the two-state controllers use both simulated sensor channels while PID uses the
    load channel, so part of the gap between them may be information rather than law. PIDPlate adds a
    proportional term on the plate's own error; ``k_plate = 0`` is PID exactly.
    """
    variants = [('PID', lambda: CONTROLLERS['PID']())]
    for k in PLATE_GAINS:
        if k == 0.0:
            continue
        variants.append(('PID + plate, k = %.0f' % k, (lambda k=k: PIDPlate(k_plate=k))))
    variants.append(('LQI', lambda: CONTROLLERS['LQI']()))
    variants.append(('MPC', lambda: CONTROLLERS['MPC']()))
    rows = []
    for label, factory in variants:
        mae, overs, plate_peak, wh = [], [], [], []
        for scenario in SCENARIOS:
            for seed in SEEDS:
                m = metrics(simulate(factory, scenario, seed))
                mae.append(m['mean_abs_error_c'])
                overs.append(m['initial_overshoot_c'])
                plate_peak.append(m['plate_peak_c'])
                wh.append(m['heater_wh'])
        rows.append({'controller': label, 'mae_c': mean(mae), 'overshoot_c': mean(overs),
                     'plate_peak_c': max(plate_peak), 'energy_wh': mean(wh)})
    return rows


def plate_channel_table(rows):
    out = [PLATE_START,
           '| Controller | MAE (°C) | Overshoot (°C) | Worst plate peak (°C) | Energy (Wh) |',
           '| --- | ---: | ---: | ---: | ---: |']
    for r in rows:
        out.append('| %s | %.2f | %.2f | %.1f | %.1f |' % (
            r['controller'], r['mae_c'], r['overshoot_c'], r['plate_peak_c'], r['energy_wh']))
    return '\n'.join([*out, PLATE_END])


CONV_START = '<!-- convection:start -->'
CONV_END = '<!-- convection:end -->'
#: convective exponents the comparison runs the plant at. 1.0 is the linear model every other table
#: uses; natural convection in air sits between 1.15 and 1.33 depending on the surface and the flow.
CONVECTION_EXPONENTS = (1.0, 1.15, 1.25, 1.33)


def convection_rows(exponents=CONVECTION_EXPONENTS, seeds=range(6)):
    """What a nonlinear convective loss does to three controllers that were tuned on the linear one.

    The plant's loss to ambient is linear in the temperature difference in every table above, and the
    Limits say so. Real natural convection in air is nearer ``dT**1.25``: at the design point the loss
    is the same - ``convection_reference_c`` renormalises the coefficient - but below it the surface
    loses less and above it loses more. The controllers keep the tuning they have; only the plant
    they face changes, and the MPC's internal model stays the linear one, which is the mistake any
    model-based law makes here.

    This is the loss-curve twin of the model-mismatch table: that one scales a coefficient the MPC
    could have measured, this one changes the shape no linear model can hold.
    """
    rows = []
    for n in exponents:
        plant = replace(NOMINAL, convection_exponent=n)
        for name in ('PID', 'LQI', 'MPC'):
            factory = CONTROLLERS[name]
            mae, overs, plate_peak, wh = [], [], [], []
            for sc in SCENARIOS:
                for seed in seeds:
                    m = metrics(simulate(factory, sc, seed, plant_override=plant))
                    mae.append(m['mean_abs_error_c'])
                    overs.append(m['initial_overshoot_c'])
                    plate_peak.append(m['plate_peak_c'])
                    wh.append(m['heater_wh'])
            rows.append({'exponent': n, 'controller': name, 'mae_c': mean(mae),
                         'overshoot_c': mean(overs), 'plate_peak_c': max(plate_peak),
                         'energy_wh': mean(wh)})
    return rows


def convection_table(rows):
    lines = [CONV_START,
             "| loss exponent | controller | mean abs error | overshoot | plate peak | energy |",
             "| ---: | --- | ---: | ---: | ---: | ---: |"]
    for r in rows:
        lines.append("| %.2f | %s | %.2f C | %.2f C | %.2f C | %.1f Wh |" % (
            r['exponent'], r['controller'], r['mae_c'], r['overshoot_c'],
            r['plate_peak_c'], r['energy_wh']))
    lines.append(CONV_END)
    return "\n".join(lines)


HORIZONS = (5, 10, 20, 45, 90)
HORIZON_START = '<!-- horizon:start -->'
HORIZON_END = '<!-- horizon:end -->'
ITER_START = '<!-- iterations:start -->'
ITER_END = '<!-- iterations:end -->'


@lru_cache(maxsize=2)
def horizon_rows(horizons=HORIZONS, seeds=range(6)):
    """What the MPC's horizon is worth: the one number in the law nobody derived.

    The Limits say the MPC solve is approximate. Its horizon is 45 steps and nothing in this
    repository says why - it is long enough to see the second setpoint change coming and short
    enough to invert a 45x45 matrix every two seconds. A receding-horizon law with a short horizon
    is a different controller, so this sweeps it: at each horizon the three scenarios over the same
    six seeds, plus the cost of one solve.
    """
    import time
    rows = []
    for h in horizons:
        factory = (lambda h=h: thermal.MPC(horizon=h))
        mae, overs, plate_peak, wh = [], [], [], []
        for sc in SCENARIOS:
            for seed in seeds:
                m = metrics(simulate(factory, sc, seed))
                mae.append(m['mean_abs_error_c'])
                overs.append(m['initial_overshoot_c'])
                plate_peak.append(m['plate_peak_c'])
                wh.append(m['heater_wh'])
        ctrl = thermal.MPC(horizon=h)
        readings = np.array([AMBIENT + 5.0, AMBIENT + 3.0])
        t0 = time.perf_counter()
        for _ in range(200):
            ctrl.update(readings, 47.0)
        solve_ms = 1000.0 * (time.perf_counter() - t0) / 200.0
        rows.append({'horizon': h, 'mae_c': mean(mae), 'overshoot_c': mean(overs),
                     'plate_peak_c': max(plate_peak), 'energy_wh': mean(wh),
                     'solve_ms': solve_ms})
    return rows


def horizon_table(rows):
    lines = [HORIZON_START,
             "| horizon, steps | mean abs error | overshoot | plate peak | energy |",
             "| ---: | ---: | ---: | ---: | ---: |"]
    # the solve time is measured too, but it is a machine number, not a plant number: it varies
    # by a few hundredths of a millisecond between runs, so it stays out of the table the test
    # compares and is quoted in the prose instead.
    for r in rows:
        lines.append("| %d | %.2f C | %.2f C | %.2f C | %.1f Wh |" % (
            r['horizon'], r['mae_c'], r['overshoot_c'], r['plate_peak_c'], r['energy_wh']))
    lines.append(HORIZON_END)
    return "\n".join(lines)


def md_to_html(md):
    """The tables in this README are simple enough that a dozen lines are a full parser."""
    out, rows = [], [line for line in md.strip().splitlines()
                     if line.strip() and not line.strip().startswith("<!--")]
    out.append("<table><thead><tr>")
    for cell in rows[0].strip("|").split("|"):
        out.append("<th>%s</th>" % cell.strip())
    out.append("</tr></thead><tbody>")
    for row in rows[2:]:
        out.append("<tr>")
        for cell in row.strip("|").split("|"):
            out.append("<td>%s</td>" % cell.strip())
        out.append("</tr>")
    out.append("</tbody></table>")
    return "".join(out)


def write_page(rows, guard, actuator, gradient, geometry, noise, plate, prop, lag, limit):
    """The demo page: the same tables the README carries, as one file that opens from the repo."""
    import shutil
    docs = ROOT / "docs"
    docs.mkdir(exist_ok=True)
    css = ("body{font-family:system-ui,sans-serif;max-width:48rem;margin:2rem auto;padding:0 1rem;"
           "line-height:1.5;color:#16181d}h1{font-size:1.6rem}h2{font-size:1.1rem;margin-top:2rem}"
           "table{border-collapse:collapse;width:100%;font-size:.9rem;margin:1rem 0}"
           "th,td{border-bottom:1px solid #e3e5ea;padding:.35rem .5rem;text-align:right}"
           "th:first-child,td:first-child{text-align:left}img{max-width:100%}")
    html = ["<!doctype html><meta charset='utf-8'><title>ThermoLab</title><style>" + css + "</style>",
            "<h1>ThermoLab</h1>",
            "<p>Three controllers, one simulated hot plate and the same 95 W power limit. PID, LQI "
            "and MPC heat a load and then meet a colder room and a load that draws heat away.</p>",
            "<h2>The three controllers</h2>",
            "<img src='response.png' alt='simulated load temperature and heater power on common axes'>",
            md_to_html(table(rows)),
            "<h2>What the sensor's own lag costs</h2>", md_to_html(lag_table(lag)),
            "<h2>The actuator's own delay</h2>", md_to_html(actuator_table(actuator)),
            "<h2>A plate guard, and the lag it has to be told to be a bound</h2>", md_to_html(guard_table(guard)),
            "<h2>A constraint over the horizon, and the state it has to be told</h2>",
            md_to_html(plate_limit_table(limit)),
            "<h2>The plate's own gradient</h2>", md_to_html(gradient_table(gradient)),
            "<h2>Reading noise</h2>", md_to_html(noise_table(noise)),
            "<h2>The second sensor</h2>", md_to_html(plate_channel_table(plate)),
            "<h2>A duty-cycled heater</h2>", md_to_html(proportion_table(prop["open_loop"]))]
    (docs / "index.html").write_text("\n".join(html) + "\n")
    shutil.copyfile(ROOT / "figures/response.png", docs / "response.png")


def replace_block(text, start, end, body):
    """Put ``body`` where the marker pair says, leaving every other byte of the file alone."""
    before = text.index(start)
    after = text.index(end, before) + len(end)
    return text[:before] + body + text[after:]


def build_page():
    """The page and its figures, from the results files the sections above left behind.

    The page carries the same tables as the README, so it is built from the committed artifacts rather
    than by re-running every sweep: one window, and a page that cannot disagree with the results files
    it is built from.
    """
    rows, demo = measure()
    plots(demo)
    animate(demo)
    load = lambda name: json.loads((ROOT / 'results' / name).read_text())
    write_page(rows, load('guard.json'), load('actuator.json'), load('gradient.json'),
               load('gradient_geometry.json'), load('noise.json'), load('plate_channel.json'),
               load('proportion.json'), load('lag.json'), load('plate_limit.json'))
    print('page: docs/index.html and both figures rebuilt from results/')


def main(argv):
    # the generator creates the directories it writes into, so deleting results/, figures/ and docs/
    # and running it is the same as deleting only the files: a missing directory used to raise
    # FileNotFoundError out of matplotlib's savefig, which read as a broken generator rather than a
    # missing mkdir
    for name in ('results', 'figures', 'docs'):
        (ROOT / name).mkdir(parents=True, exist_ok=True)
    if '--only' in argv:
        name = argv[argv.index('--only') + 1]
        if name == 'page':
            build_page()
            return
        build_section(name)
        return
    for section, _c, _t, _s, _e, _j in SECTIONS:
        build_section(section)
    build_page()
    print('Wrote the README tables, the results files, two figures and the page.')


CUTOUT_START = '<!-- cutout:start -->'
#: the biased-sensor watchdog, the section that closes the last omission in the Limits
BIAS_START = '<!-- bias:start -->'
BIAS_END = '<!-- bias:end -->'
CUTOUT_END = '<!-- cutout:end -->'

#: (which reading the cutout watches, limit, sensor time constant, hysteresis)
CUTOUT_CASES = (
    ("probe", 52.0, 0.0, 2.0), ("probe", 52.0, 30.0, 2.0),
    ("probe", 47.5, 0.0, 2.0), ("probe", 47.5, 30.0, 2.0),
    ("plate", 49.0, 0.0, 2.0), ("plate", 49.0, 30.0, 2.0),
    ("plate", 46.0, 0.0, 2.0), ("plate", 46.0, 30.0, 2.0),
)


def cutout_rows(scenario="nominal", seed=0):
    """What a hard over-temperature cutout can and cannot protect, on the temperature it can see.

    The Limits say this is not a safety design for a physical heater. The piece every real heater has
    and no table here does is the thermostat: a switch that removes the element whatever the
    controller wants. It watches one reading, and the question the table answers is which one - a real
    probe is on the load, and the limit that matters is on the plate.
    """
    import thermal
    rows = []
    for watches, limit, tau, hyst in CUTOUT_CASES:
        made = {}

        def factory():
            made['c'] = thermal.Cutout(thermal.MPC(), limit, hyst, 1 if watches == "probe" else 0)
            return made['c']

        trace = thermal.simulate(factory, scenario, seed, sensor_tau_s=tau)
        m = thermal.metrics(trace)
        c = made['c']
        rows.append({"watches": watches, "limit_c": limit, "sensor_tau_s": tau,
                     "hysteresis_c": hyst, "plate_peak_c": m["plate_peak_c"],
                     "mean_abs_error_c": m["mean_abs_error_c"], "trips": c.trips,
                     "off_pct": 100.0 * c.off_samples / float(len(trace)),
                     "energy_wh": m["heater_wh"]})
    return rows


def cutout_table(rows):
    out = [CUTOUT_START,
           '| the cutout watches | limit (°C) | sensor time constant (s) | plate peak (°C) |'
           ' mean error (°C) | trips | element off (%) | energy (Wh) |',
           '| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |']
    for r in rows:
        out.append('| %s | %.1f | %g | %.2f | %.2f | %d | %.1f | %.1f |' % (
            r["watches"], r["limit_c"], r["sensor_tau_s"], r["plate_peak_c"],
            r["mean_abs_error_c"], r["trips"], r["off_pct"], r["energy_wh"]))
    return '\n'.join([*out, CUTOUT_END])



WATCHDOG_START = '<!-- watchdog:start -->'
WATCHDOG_END = '<!-- watchdog:end -->'
VOTE_START = '<!-- cutout_vote:start -->'
VOTE_END = '<!-- cutout_vote:end -->'

#: the cutout's own limit, °C, and the band it re-arms on. The plate is what the limit is for; 52 is
#: under the 55.4 the plate reaches unguarded and over the 49.6 a plate cutout holds it to.
VOTE_LIMIT_C = 52.0
VOTE_HYSTERESIS_C = 2.0
#: a probe that has failed, K: the load channel reads this from the first sample on. 30 is a probe
#: that says the load is cold, which is the failure that blinds a cutout; 80 is one that says it is
#: hot, which is the failure that costs production instead.
VOTE_STUCK_LOW_C = 30.0
VOTE_STUCK_HIGH_C = 80.0

#: (what the cutout watches, the fault, the channels it reads)
VOTE_CASES = (
    ("probe", None, (1,)),
    ("probe", "stuck low", (1,)),
    ("plate", None, (0,)),
    ("plate", "stuck low", (0,)),
    ("probe or plate", None, (0, 1)),
    ("probe or plate", "stuck low", (0, 1)),
    ("probe or plate", "stuck high", (0, 1)),
)


def cutout_vote_rows(scenario="nominal", seed=0, limit_c=VOTE_LIMIT_C,
                     hysteresis_c=VOTE_HYSTERESIS_C, cases=VOTE_CASES):
    """What a cutout is worth when the sensor it trusts has failed, which is the case it exists for.

    The section above prices a cutout against the temperature it can see, and the Limits close by
    saying this is still not firmware: no watchdog, no independent sensor, no fail-safe path. The
    first of those three is the one a simulation can answer, because it is not about a second piece
    of code but about a second reading: a cutout on one probe is only as good as that probe, and a
    probe that fails low is a probe that tells the switch the load is cold while the plate cooks.

    ``thermal.simulate(sensor_fault=...)`` sticks a channel at a value, so the failure is a sensor
    that has failed rather than drifted, and ``Cutout(channels=(0, 1))`` is a switch that takes the
    highest reading it is given - an OR vote, which is what a heater's over-temperature trip is,
    since either sensor reading high is reason enough to cut the element.
    """
    import thermal
    rows = []
    for watches, fault, channels in cases:
        value = None
        if fault == "stuck low":
            value = VOTE_STUCK_LOW_C
        elif fault == "stuck high":
            value = VOTE_STUCK_HIGH_C
        made = {}

        def factory(channels=channels):
            made['c'] = thermal.Cutout(thermal.MPC(), limit_c, hysteresis_c, channels=channels)
            return made['c']

        sensor_fault = None if value is None else {"channel": 1, "value": value}
        trace = thermal.simulate(factory, scenario, seed, sensor_fault=sensor_fault)
        m = thermal.metrics(trace)
        c = made['c']
        rows.append({"watches": watches, "fault": fault or "none", "channels": list(channels),
                     "limit_c": limit_c, "plate_peak_c": m["plate_peak_c"],
                     "mean_abs_error_c": m["mean_abs_error_c"], "trips": c.trips,
                     "off_pct": 100.0 * c.off_samples / float(len(trace)),
                     "held": bool(m["plate_peak_c"] <= limit_c + hysteresis_c),
                     "energy_wh": m["heater_wh"]})
    return rows


#: how much a channel has to move between samples to count as alive, K. The reading noise is 0.15 K,
#: so a healthy channel moves about 0.21 K sample to sample and a frozen one moves nothing at all.
WATCHDOG_DEAD_BAND_K = 0.02


#: the three readings a watchdog is asked about: a healthy probe, and one stuck at each end
WATCHDOG_CASES = (("none", None), ("stuck low", VOTE_STUCK_LOW_C), ("stuck high", VOTE_STUCK_HIGH_C))


def watchdog_rows(cases=WATCHDOG_CASES, scenario="nominal", seed=0,
                  dead_band_k=WATCHDOG_DEAD_BAND_K):
    """The watchdog the Limits say is still absent: which channel failed, rather than a vote that stops.

    The OR vote in the table above is what a heater's trip is, and it has one failure mode the Limits
    name: a probe stuck high stops a cell that is fine, and a probe stuck low leaves the cutout silent
    while the plate cooks. Neither is an identification. A watchdog compares the two channels instead
    of voting them, and the comparison that needs no model is whether a channel is still moving: the
    readings carry 0.15 K of noise, so a live channel's sample-to-sample difference has a standard
    deviation of about 0.21 K and a channel that has frozen has none at all.

    ``simulate`` hands the readings out through ``readings_out``, because the trace carries the
    plant's own states and a frozen reading is not visible in them.

    What this can and cannot name is in the answer: it catches a reading that has stopped, which is
    the failure modelled here, and it would not catch a sensor that is alive and wrong - a bias needs
    a comparison against the model, and that is a different watchdog.
    """
    import thermal
    rows = []
    for fault, value in cases:
        sensor_fault = None if value is None else {"channel": 1, "value": value}
        out = []
        thermal.simulate(lambda: thermal.MPC(), scenario, seed, sensor_fault=sensor_fault,
                         readings_out=out)
        r = np.asarray(out, dtype=float)
        moved = np.std(np.diff(r, axis=0), axis=0)
        dead = [i for i in range(2) if moved[i] < dead_band_k]
        named = dead[0] if len(dead) == 1 else None
        rows.append({"fault": fault or "none", "moved": [float(x) for x in moved],
                     "named": named, "named_name": None if named is None else ("plate" if named == 0 else "probe"),
                     "right": (named is None) if value is None else (named == 1),
                     "disagreement_k": float(np.max(np.abs(r[:, 0] - r[:, 1])))})
    return rows



#: biases on each channel, K: a sensor that is alive and wrong rather than stopped
BIAS_WATCHDOG_CASES = (("none", None, 0.0), ("probe +1 K", 1, 1.0), ("probe +2 K", 1, 2.0),
                       ("probe +5 K", 1, 5.0), ("probe +10 K", 1, 10.0),
                       ("plate +2 K", 0, 2.0), ("plate +5 K", 0, 5.0), ("plate +10 K", 0, 10.0))

#: the power bins the healthy difference between the channels is tabulated at, W
BIAS_POWER_BINS = 12


def _healthy_band(readings):
    """The band the two channels' difference stays inside on a healthy run, K.

    The plate is the heater side, so on average it is the hotter of the two; but the probe lags it,
    so during a cooling transient the probe can be the hotter one for a while. The healthy run says
    how far that goes, and that is the reference a biased channel has to break out of.
    """
    d = np.asarray(readings, dtype=float)[:, 0] - np.asarray(readings, dtype=float)[:, 1]
    return float(np.min(d)), float(np.max(d))


def bias_watchdog_rows(cases=BIAS_WATCHDOG_CASES, scenario="nominal", seed=0,
                       threshold_k=1.0):
    """The watchdog the Limits say is still absent: a sensor that is alive and wrong.

    The frozen-reading watchdog above catches a channel that has stopped moving. A biased channel is
    still moving, so the only thing left to compare it against is the other channel. The two channels
    are the two nodes of the model, so their difference is the conduction drop across the plate, and
    a healthy cell keeps it inside a band - positive most of the time, because the plate is the
    heater side, and briefly negative during a cooling transient, because the probe lags it. That
    band is the reference, and it comes from the same cell doing the same job with no fault.

    What the difference can say: a bias on either channel pushes the difference out of the band, and
    the direction says which way the pair is inconsistent - below the floor is a probe reading high
    (or a plate reading low), above the ceiling the other way round. What it cannot say is which of
    the two is the one that is wrong, because a bias on either moves the same difference the same
    way. Naming it needs a third reference - the model - and the model's own error on this cell is
    the loss coefficient, which the section above prices at whole degrees.

    The control is the healthy row: the band is its own, so its excursion is zero by construction,
    and every case in the table is read against that band rather than against a threshold chosen
    here.
    """
    import thermal
    out = []
    thermal.simulate(lambda: thermal.MPC(), scenario, seed, readings_out=out)
    floor_k, ceiling_k = _healthy_band(out)
    rows = []
    for name, channel, bias in cases:
        if channel is None:
            r = np.asarray(out, dtype=float)
        else:
            got = []
            thermal.simulate(lambda: thermal.MPC(), scenario, seed,
                             sensor_fault={"channel": channel, "bias": bias}, readings_out=got)
            r = np.asarray(got, dtype=float)
        d = r[:, 0] - r[:, 1]
        below = max(0.0, floor_k - float(np.min(d)))
        above = max(0.0, float(np.max(d)) - ceiling_k)
        rows.append({"case": name, "bias_k": bias, "channel": channel,
                     "difference_min_k": float(np.min(d)), "difference_max_k": float(np.max(d)),
                     "below_k": below, "above_k": above,
                     "excursion_k": max(below, above),
                     "side": "below the floor" if below > above else "above the ceiling",
                     "detected": bool(max(below, above) > threshold_k)})
    return rows


def bias_watchdog_table(rows, threshold_k=1.0):
    out = [BIAS_START,
           "| the sensor | the two channels differ by, least | most | out of the healthy band "
           "| which side | detected |",
           "| --- | ---: | ---: | ---: | --- | --- |"]
    for r in rows:
        out.append("| %s | %.2f K | %.2f K | %.2f K | %s | %s |" % (
            r["case"], r["difference_min_k"], r["difference_max_k"], r["excursion_k"],
            r["side"], "yes" if r["detected"] else "no"))
    return "\n".join([*out, BIAS_END])


def watchdog_table(rows):
    out = [WATCHDOG_START,
           "| the probe | channel that has stopped moving | the right one | the two channels disagree by |",
           "| --- | --- | --- | ---: |"]
    for r in rows:
        out.append("| %s | %s | %s | %.1f K |" % (
            r["fault"], r["named_name"] or "neither",
            "yes" if r["right"] else "no", r["disagreement_k"]))
    return "\n".join([*out, WATCHDOG_END])


def cutout_vote_table(rows):
    out = [VOTE_START,
           '| the cutout watches | the probe | plate peak (°C) | the plate is held | trips'
           ' | element off (%) | mean error (°C) |',
           '| --- | --- | ---: | --- | ---: | ---: | ---: |']
    for r in rows:
        out.append('| %s | %s | %.2f | %s | %d | %.1f | %.2f |' % (
            r["watches"], r["fault"], r["plate_peak_c"], "yes" if r["held"] else "no",
            r["trips"], r["off_pct"], r["mean_abs_error_c"]))
    return '\n'.join([*out, VOTE_END])


DEGRADED_START = '<!-- degraded:start -->'
DEGRADED_END = '<!-- degraded:end -->'

#: how many samples the degraded-mode controller judges a channel's movement over. The reading noise
#: is 0.15 K, so a live channel moves about 0.21 K sample to sample and a frozen one moves nothing;
#: the window is how long a frozen one takes to be noticed, and the sweep prices both ends of that
DEGRADED_WINDOWS = (10, 50, 100)
DEGRADED_DEAD_BAND_K = 0.02

#: the failures this section runs: a healthy cell, a probe stuck at each end, the plate channel stuck
#: cold while the load channel is live (the case where a substitution must not be mistaken for an
#: independent plate limit), and both channels frozen at once
DEGRADED_CASES = (
    ("healthy", None),
    ("probe stuck low", {"channel": 1, "value": VOTE_STUCK_LOW_C}),
    ("probe stuck high", {"channel": 1, "value": VOTE_STUCK_HIGH_C}),
    ("plate stuck cold", {"channel": 0, "value": VOTE_STUCK_LOW_C}),
    ("both stuck cold", [{"channel": 0, "value": VOTE_STUCK_LOW_C},
                         {"channel": 1, "value": VOTE_STUCK_LOW_C}]),
)


def degraded_rows(cases=DEGRADED_CASES, windows=DEGRADED_WINDOWS, scenario="nominal", seed=0,
                  limit_c=VOTE_LIMIT_C, hysteresis_c=VOTE_HYSTERESIS_C,
                  dead_band_k=DEGRADED_DEAD_BAND_K):
    """What running on the surviving sensor buys, and what it does not: the trip is not one of them.

    The watchdog section names the failed channel and the OR vote stops the cell whichever way the
    probe failed. ``thermal.DegradedMode`` is the other choice - feed the surviving reading into both
    slots so the controller keeps a live signal and the cell keeps making parts - and the point of
    this table is where that choice stops being safe. The switch is wrapped *around* the degraded
    controller, never inside it: ``Cutout(DegradedMode(...))`` leaves the cutout watching the raw
    readings, so a substitution can never talk it out of tripping, and a probe stuck at 80 C still
    stops the cell.

    The two rows that are not about production are the plate channel stuck cold with the load channel
    live, where no temperature limit can see the plate through a frozen reading and the degraded
    controller keeps running anyway, and both channels frozen at once, where the wrapper commands
    nothing at all rather than heat on a stale number.
    """
    import thermal
    rows = []
    for label, fault in cases:
        for window in (None, *windows):
            made = {}

            def factory(window=window):
                if window is None:
                    cutout = thermal.Cutout(thermal.MPC(), limit_c, hysteresis_c, channels=(0, 1))
                    made['c'], made['d'] = cutout, None
                    return cutout
                degraded = thermal.DegradedMode(thermal.MPC(), window=window,
                                                dead_band_k=dead_band_k)
                cutout = thermal.Cutout(degraded, limit_c, hysteresis_c, channels=(0, 1))
                made['c'], made['d'] = cutout, degraded
                return cutout

            trace = thermal.simulate(factory, scenario, seed, sensor_fault=fault)
            m = thermal.metrics(trace)
            watts = np.asarray(trace)[:, 4]
            cutout, degraded = made['c'], made['d']
            rows.append({"fault": label, "window": window,
                         "switched": bool(degraded.dead) if degraded is not None else False,
                         "stopped": bool(degraded.stopped) if degraded is not None else False,
                         "plate_peak_c": m["plate_peak_c"],
                         "mean_abs_error_c": m["mean_abs_error_c"],
                         "trips": cutout.trips,
                         "off_pct": 100.0 * float(np.mean(watts < 1e-6)),
                         #: under the limit itself, not under the limit plus its band: this table is
                         #: about a safety claim, so the column is the limit and not the switch
                         "held": bool(m["plate_peak_c"] <= limit_c)})
    return rows


def degraded_table(rows):
    out = [DEGRADED_START,
           '| the sensor that failed | the degraded mode | window (samples) | plate peak (°C)'
           ' | under the limit | trips | element off (%) | mean error (°C) |',
           '| --- | --- | ---: | ---: | --- | ---: | ---: | ---: |']
    for r in rows:
        out.append('| %s | %s | %s | %.2f | %s | %d | %.1f | %.2f |' % (
            r["fault"], "off" if r["window"] is None else "on",
            "-" if r["window"] is None else str(r["window"]),
            r["plate_peak_c"], "yes" if r["held"] else "no", r["trips"], r["off_pct"],
            r["mean_abs_error_c"]))
    return '\n'.join([*out, DEGRADED_END])

ITERATIONS = (3, 5, 10, 20, 35, 100, 400)


def iteration_rows(iterations=ITERATIONS, seeds=range(6)):
    """How approximate the MPC solve is: the iteration count, swept against a converged solve.

    The Limits say the MPC solve is approximate and constrains power rather than plate temperature.
    The horizon section prices the horizon and this one prices the other half of the same sentence:
    the projected-gradient loop runs a fixed 35 iterations whatever state it starts from, so the
    command it returns is not the minimiser. At 400 iterations the loop has stopped moving on this
    plant, which makes that row the reference, and the rows below it say what each cheaper solve
    costs in the plant's own numbers.
    """
    rows = []
    for it in iterations:
        factory = (lambda it=it: thermal.MPC(iterations=it))
        mae, overs, plate_peak, wh = [], [], [], []
        for sc in SCENARIOS:
            for seed in seeds:
                m = metrics(simulate(factory, sc, seed))
                mae.append(m['mean_abs_error_c'])
                overs.append(m['initial_overshoot_c'])
                plate_peak.append(m['plate_peak_c'])
                wh.append(m['heater_wh'])
        rows.append({'iterations': it, 'mae_c': mean(mae), 'overshoot_c': mean(overs),
                     'plate_peak_c': max(plate_peak), 'energy_wh': mean(wh)})
    return rows


def iteration_table(rows):
    lines = [ITER_START,
             "| iterations per solve | mean abs error | overshoot | plate peak | energy |",
             "| ---: | ---: | ---: | ---: | ---: |"]
    for r in rows:
        lines.append("| %d | %.2f C | %.2f C | %.2f C | %.1f Wh |" % (
            r['iterations'], r['mae_c'], r['overshoot_c'], r['plate_peak_c'], r['energy_wh']))
    lines.append(ITER_END)
    return "\n".join(lines)


def proportion_both():
    """The duty-cycled heater's open-loop rows and the closed-loop rows that go with them."""
    return {"open_loop": proportion_rows(), "closed_loop": proportion_control_rows()}


def measure_rows():
    """The three-controller comparison, which is the table the rest of the file is scored against."""
    return measure()[0]


#: the section that closes the Limits' last omission: which channel is the biased one
#: the calibration run the bias section's closing paragraph proposes, and what it cannot measure
CAL_START = '<!-- calibration:start -->'
CAL_END = '<!-- calibration:end -->'
BIAS_SIZE_START = '<!-- bias_size:start -->'
BIAS_SIZE_END = '<!-- bias_size:end -->'

RESID_START = '<!-- residual:start -->'
RESID_END = '<!-- residual:end -->'

#: the faults the residual test is asked about: the biases the band above is asked about, plus the
#: small ones, because a residual is averaged over a run and does not have to fight the noise
RESIDUAL_CASES = (("none", None, 0.0), ("probe +1 K", 1, 1.0), ("probe +2 K", 1, 2.0),
                  ("probe +5 K", 1, 5.0), ("plate +1 K", 0, 1.0), ("plate +2 K", 0, 2.0),
                  ("plate +5 K", 0, 5.0))

#: how wrong the model's loss coefficients can be, x nominal - the coefficient the Limits say nobody
#: measures, swept over the factor of four either side of it that a datasheet and a surface finish
#: between them can produce
RESIDUAL_MODEL_SCALES = (0.5, 1.0, 1.5, 2.0)

#: the observer's correction gain per sample, K of innovation turned into K of state: 0 is the
#: open-loop simulator, and 1 would follow the plate reading exactly
RESIDUAL_GAINS = (0.0, 0.02, 0.1, 0.3)

#: what counts as a disagreement rather than a residual, K
RESIDUAL_THRESHOLD_K = 0.5

#: the three faults the gain is swept on: nothing, a probe 2 K high, a plate 2 K high
RESIDUAL_GAIN_CASES = (("none", None, 0.0), ("probe +2 K", 1, 2.0), ("plate +2 K", 0, 2.0))


def _model_trajectory(model, trace, readings=None, gain=0.0):
    """What the model says the two nodes are, sample by sample, given the command the cell received.

    The model is stepped with the watts the plant actually got and the ambient it actually saw, from
    the same initial state. With ``gain`` at zero it takes no correction from the readings at all,
    which is what leaves a residual to look at, and its error is the integral of the model's error
    over the run. With a gain it is an observer: the plate's innovation is fed back into the plate
    state, and the load follows through the coupling.
    """
    _t, _target, _plate, _load, watts, _extraction, ambient = trace.T
    x = np.array([AMBIENT, AMBIENT], dtype=float)
    pred = np.empty((len(trace), 2), dtype=float)
    for k in range(len(trace)):
        if gain > 0.0 and readings is not None:
            x = x.copy()
            x[0] += gain * (float(readings[k][0]) - x[0])
        pred[k] = x
        x = model.step(x, float(watts[k]), float(ambient[k]))
    return pred


def _residual_run(case, channel, bias, scale=1.0, gain=0.0, scenario="nominal", seed=0,
                  threshold_k=RESIDUAL_THRESHOLD_K, model_losses=None, model_coupling=None):
    """One fault, one model, one observer: the two residuals and what they say.

    The diagnosis is the sign of the difference between the residuals. A probe reading high makes
    the probe's residual positive and leaves the plate's where it was; a plate reading high does the
    mirror of it. A model whose losses are wrong moves both residuals the same way, because both
    predictions come from the same model - so the model's error lands in the common part and cancels
    in the difference. That is the whole separation, and it is why the common part is printed beside
    the difference rather than folded into it.
    """
    if model_losses is None:
        model_losses = (NOMINAL.plate_loss_w_per_k * scale, NOMINAL.load_loss_w_per_k * scale)
    model = Plant(plate_loss_w_per_k=model_losses[0], load_loss_w_per_k=model_losses[1],
                  coupling_w_per_k=NOMINAL.coupling_w_per_k if model_coupling is None else model_coupling)
    fault = None if channel is None else {"channel": channel, "bias": bias}
    out = []
    trace = simulate(lambda: thermal.MPC(), scenario, seed, sensor_fault=fault, readings_out=out)
    r = np.asarray(out, dtype=float) - _model_trajectory(model, trace, out, gain)
    plate_k, probe_k = float(np.mean(r[:, 0])), float(np.mean(r[:, 1]))
    common_k = 0.5 * (plate_k + probe_k)
    difference_k = probe_k - plate_k
    if difference_k > threshold_k:
        named = "the probe"
    elif difference_k < -threshold_k:
        named = "the plate"
    else:
        named = "neither"
    expected = {None: "neither", 1: "the probe", 0: "the plate"}[channel]
    return {"case": case, "loss_scale": scale, "gain": gain, "bias_k": bias, "channel": channel,
            "plate_k": plate_k, "probe_k": probe_k, "common_k": common_k,
            "difference_k": difference_k, "named": named, "right": named == expected}


def bias_attenuation_rows(cases=RESIDUAL_CASES, scales=RESIDUAL_MODEL_SCALES):
    """How much of a known bias survives in the residual difference, against how wrong the model is.

    The diagnosis is the sign of the difference between the two residuals, and the docstring above says
    the model's error lands in the common part and cancels in the difference. It cancels to first order
    and not exactly: the plate's prediction is more sensitive to the loss coefficient than the probe's,
    because the plate is the node the loss acts on. So a bias read off the difference is attenuated by
    a factor that depends on the model's own error, and the attenuation is what the Limits mean by
    "cannot say by how much".

    The control is the exact-model row: at a scale of 1.0 the attenuation has to be 1.000, because a
    model that is right leaves the bias in the difference undiminished.
    """
    rows = []
    for scale in scales:
        for name, channel, bias in cases:
            if channel is None or bias == 0.0:
                continue
            r = _residual_run(name, channel, bias, scale, 0.0)
            rows.append({"loss_scale": scale, "case": name, "channel": channel, "bias_k": bias,
                         "difference_k": r["difference_k"],
                         "attenuation": r["difference_k"] / bias,
                         "named": r["named"], "right": r["right"]})
    return rows


def bias_attenuation_table(rows) -> str:
    """One column per bias size, one row per model scale: the attenuation of the difference."""
    scales = sorted({r["loss_scale"] for r in rows})
    cases = []
    for r in rows:
        if r["case"] not in cases:
            cases.append(r["case"])
    by = {(r["loss_scale"], r["case"]): r for r in rows}
    out = ["| the model's loss | " + " | ".join(cases) + " |",
           "| ---: | " + " | ".join("---:" for _ in cases) + " |"]
    for scale in scales:
        cells = ["%.2f" % by[(scale, c)]["attenuation"] if (scale, c) in by else "-" for c in cases]
        out.append("| %.1fx | " % scale + " | ".join(cells) + " |")
    return "\n".join(out)


def bias_attenuation_markdown(rows) -> str:
    import textwrap
    table = bias_attenuation_table(rows)
    ones = [r for r in rows if r["bias_k"] == 1.0]
    probes = [r for r in ones if r["channel"] == 1]
    plates = [r for r in ones if r["channel"] == 0]
    exact = [r for r in rows if r["loss_scale"] == 1.0]
    exact_err = max(abs(abs(r["attenuation"]) - 1.0) for r in exact)
    out = [BIAS_SIZE_START, table, ""]
    out.append(textwrap.fill(
        "Every cell is the residual difference divided by the bias that made it, so 1.00 is a bias read "
        "off exactly and a negative cell is the same thing on the other channel. The 1.0x row is the "
        "control: it is within %.0f%% of the bias on every case, so a model that is right leaves the "
        "difference essentially undiminished - the small excess is the controller acting on the biased "
        "reading, which moves the trajectory the model is predicting. Away from it the attenuation is "
        "not one and it is not the same on the two channels: a one kelvin bias reads between %.2f and "
        "%.2f on the probe and between %.2f and %.2f on the plate, a factor of %.1f, because the plate "
        "is the node the loss acts on and the model's error is not quite common to the two predictions. "
        "That is the whole of why the size cannot be read off: dividing the difference by the wrong "
        "attenuation is a factor-of-%.1f error on the answer, and the attenuation is a function of the "
        "one number nobody measured. What would fix it is not a better estimator but a measured loss "
        "coefficient - a single calibration run at a known power would narrow the band the attenuation "
        "sits in, and the diagnosis already prints the common part that would give it." % (
            100.0 * exact_err,
            min(r["attenuation"] for r in probes), max(r["attenuation"] for r in probes),
            min(abs(r["attenuation"]) for r in plates), max(abs(r["attenuation"]) for r in plates),
            max(r["attenuation"] for r in probes) / min(r["attenuation"] for r in probes),
            max(r["attenuation"] for r in probes) / min(r["attenuation"] for r in probes)),
        width=92))
    out.append(BIAS_SIZE_END)
    return "\n".join(out)


def model_residual_rows(cases=RESIDUAL_CASES, scales=RESIDUAL_MODEL_SCALES,
                        gains=RESIDUAL_GAINS, gain_cases=RESIDUAL_GAIN_CASES):
    """Which channel is the biased one, and what the model has to be worth to say so.

    The band above can say that one of the two channels is lying and not which, because a bias on
    either moves the difference between the channels the same way. The third reference that can
    separate them is the plant model: the nominal two-node model, stepped with the command the cell
    actually received, against what each channel read. Two residuals come out of it, and the pair is
    the diagnosis - the difference identifies the sensor, the common part is the model.

    Three questions, three tables. With the model exact, does the pair name the channel? With the
    model's loss wrong by up to a factor of four, does the sign still survive, and how far is the
    size off? And with an observer that corrects itself from the plate reading, what does the
    correction buy and what does it hide?
    """
    exact = [_residual_run(name, channel, bias, 1.0, 0.0) for name, channel, bias in cases]
    sweep = [_residual_run(name, channel, bias, scale, 0.0)
             for scale in scales for name, channel, bias in cases]
    gain = [_residual_run(name, channel, bias, 0.5, g)
            for g in gains for name, channel, bias in gain_cases]
    return {"exact": exact, "sweep": sweep, "gain": gain}


def residual_table(rows):
    """Three tables in one block: the exact model, the model swept, and the observer's gain."""
    out = [RESID_START,
           "| the sensor | residual on the plate | on the probe | their difference | what that names |",
           "| --- | ---: | ---: | ---: | --- |"]
    for r in rows["exact"]:
        out.append("| %s | %+.2f K | %+.2f K | %+.2f K | %s |" % (
            r["case"], r["plate_k"], r["probe_k"], r["difference_k"], r["named"]))
    out.extend(["",
                "| the model's loss is | the sensor | residual on the plate | on the probe "
                "| their difference | both together | what that names | names it right |",
                "| ---: | --- | ---: | ---: | ---: | ---: | --- | --- |"])
    for r in rows["sweep"]:
        out.append("| x%.1f | %s | %+.2f K | %+.2f K | %+.2f K | %+.2f K | %s | %s |" % (
            r["loss_scale"], r["case"], r["plate_k"], r["probe_k"], r["difference_k"],
            r["common_k"], r["named"], "yes" if r["right"] else "no"))
    out.extend(["",
                "| the observer's gain | the sensor | residual on the plate | on the probe "
                "| their difference | both together | what that names | names it right |",
                "| ---: | --- | ---: | ---: | ---: | ---: | --- | --- |"])
    for r in rows["gain"]:
        out.append("| %.2f | %s | %+.2f K | %+.2f K | %+.2f K | %+.2f K | %s | %s |" % (
            r["gain"], r["case"], r["plate_k"], r["probe_k"], r["difference_k"], r["common_k"],
            r["named"], "yes" if r["right"] else "no"))
    out.append(RESID_END)
    return "\n".join(out)


#: Every section the generator can write: the name ``--only`` takes, the function that computes it,
#: the function that prints its table, the marker pair it owns in the README, and the file under
#: results/ it leaves behind. Functions are named rather than referenced because the ones below this
#: point are defined further down the file, and the whole run is about two and a half minutes - longer
#: than one command window - so a section at a time is how it gets verified: same rows, same table
#: function, same block, one section per window.
SECTIONS = (
    ("main", "measure_rows", "table", START, END, "bench.json"),
    ("lag", "lag_rows", "lag_table", LAG_START, LAG_END, "lag.json"),
    ("actuator", "actuator_rows", "actuator_table", ALAG_START, ALAG_END, "actuator.json"),
    ("gradient", "gradient_rows", "gradient_table", GRAD_START, GRAD_END, "gradient.json"),
    ("rings", "ring_convergence_rows", "ring_convergence_markdown", RING_START, RING_END, "rings.json"),
    ("geometry", "geometry_rows", "geometry_table", GEOM_START, GEOM_END, "gradient_geometry.json"),
    ("cut", "cut_rows", "cut_table", CUT_START, CUT_END, "gradient_cut.json"),
    ("bias", "bias_watchdog_rows", "bias_watchdog_table", BIAS_START, BIAS_END, "bias_watchdog.json"),
    ("bias_size", "bias_attenuation_rows", "bias_attenuation_markdown",
     BIAS_SIZE_START, BIAS_SIZE_END, "bias_size.json"),
    ("calibration", "calibration_rows", "calibration_markdown",
     CAL_START, CAL_END, "calibration.json"),
    ("residual", "model_residual_rows", "residual_table", RESID_START, RESID_END,
     "residual.json"),
    ("guard", "guard_rows", "guard_table", GUARD_START, GUARD_END, "guard.json"),
    ("plate_limit", "plate_limit_rows", "plate_limit_table", LIMIT_START, LIMIT_END,
     "plate_limit.json"),
    ("plate_channel", "plate_channel_rows", "plate_channel_table", PLATE_START, PLATE_END,
     "plate_channel.json"),
    ("noise", "noise_rows", "noise_table", NOISE_START, NOISE_END, "noise.json"),
    ("proportion", "proportion_both", "proportion_table", PROP_START, PROP_END, "proportion.json"),
    ("proportion_control", "proportion_both", "proportion_control_table", PCTRL_START, PCTRL_END,
     "proportion.json"),
    ("min_on", "min_on_rows", "min_on_table", MINON_START, MINON_END, "min_on.json"),
    ("cutout", "cutout_rows", "cutout_table", CUTOUT_START, CUTOUT_END, "cutout.json"),
    ("convection", "convection_rows", "convection_table", CONV_START, CONV_END, "convection.json"),
    ("horizon", "horizon_rows", "horizon_table", HORIZON_START, HORIZON_END, "horizon.json"),
    ("iterations", "iteration_rows", "iteration_table", ITER_START, ITER_END, "iterations.json"),
    ("watchdog", "watchdog_rows", "watchdog_table", WATCHDOG_START, WATCHDOG_END,
     "watchdog.json"),
    ("cutout_vote", "cutout_vote_rows", "cutout_vote_table", VOTE_START, VOTE_END,
     "cutout_vote.json"),
    ("degraded", "degraded_rows", "degraded_table", DEGRADED_START, DEGRADED_END,
     "degraded.json"),
)

#: the sections whose rows are a dict of two tables, and which half of it the section prints
_SPLIT_SECTIONS = {"proportion": "open_loop", "proportion_control": "closed_loop"}

#: fields that are machine numbers rather than plant numbers, and so cannot go in a results file: the
#: horizon section measures its own solve time, which varies by hundredths of a millisecond between
#: runs and would make the artifact differ from itself in a fresh clone. The table leaves it out for
#: the same reason, and the prose quotes it.
_VOLATILE = {"horizon": ("solve_ms",)}


def _artifact(rows, section):
    """The rows as they can be written down: no machine numbers, because they do not reproduce."""
    drop = _VOLATILE.get(section)
    if not drop:
        return rows
    return [{k: v for k, v in row.items() if k not in drop} for row in rows]


def _call(name):
    return globals()[name]()


def build_section(name):
    """One section, in one command window: its rows, its results file, its block in the README."""
    for section, compute, table_fn, start, end, json_name in SECTIONS:
        if section != name:
            continue
        rows = _call(compute)
        printed = rows[_SPLIT_SECTIONS[section]] if section in _SPLIT_SECTIONS else rows
        (ROOT / 'results').mkdir(exist_ok=True)
        (ROOT / 'results' / json_name).write_text(
            json.dumps(_artifact(rows, section), indent=2, allow_nan=False) + '\n')
        dest = ROOT / 'README.md'
        dest.write_text(replace_block(dest.read_text(), start, end, globals()[table_fn](printed)))
        print('section %s: %d rows, results/%s and the README block rewritten'
              % (section, len(printed), json_name))
        return
    raise SystemExit('unknown section %r; the sections are %s'
                     % (name, ', '.join(s[0] for s in SECTIONS)))


#: the coupling the calibration run has to be told, W/K. It is the other number nobody measured: the
#: one steady-state point fixes both losses *given* the coupling, because the load's own balance reads
#: its loss off the difference between the two readings - and that difference is the coupling's share
#: of it. The plant's own coupling is 5.
CALIBRATION_COUPLINGS = (3.0, 4.0, 5.0, 6.5, 8.0)
#: the power the calibration run holds, W: a setpoint the cell actually works at
CALIBRATION_POWER_W = 42.5


def calibration_point(power_w: float = CALIBRATION_POWER_W, ambient_c: float = AMBIENT,
                      plant=None):
    """The one steady state a calibration run gives: hold a known power and wait.

    With the element at a fixed ``P`` and the room still, the cell settles where every watt in leaves
    through the two losses. Both channels are instrumented, so the run gives two temperatures and not
    one, and the load's own balance reads its loss off the difference between them:

        UA_load = k_c (T_plate - T_load) / (T_load - T_amb)
        UA_plate = (P - UA_load (T_load - T_amb)) / (T_plate - T_amb)

    which is two equations and two unknowns once ``k_c`` is known - and ``k_c`` is not measured.
    """
    plant = NOMINAL if plant is None else plant
    x = np.array([ambient_c, ambient_c], dtype=float)
    for _ in range(400000):
        nxt = plant.step(x, power_w, ambient_c)
        if float(np.max(np.abs(nxt - x))) < 1e-11:
            x = nxt
            break
        x = nxt
    return {"power_w": power_w, "plate_c": float(x[0]), "load_c": float(x[1]),
            "ambient_c": ambient_c,
            "rise_plate_k": float(x[0]) - ambient_c, "rise_load_k": float(x[1]) - ambient_c}


def calibration_fit(point, coupling_w_per_k: float) -> tuple:
    """The two losses one steady-state point gives, for an assumed coupling."""
    rise_p, rise_l = point["rise_plate_k"], point["rise_load_k"]
    if rise_l <= 0.0:
        raise ValueError("the load has to be above ambient to read a loss off it")
    load_loss = coupling_w_per_k * (rise_p - rise_l) / rise_l
    plate_loss = (point["power_w"] - load_loss * rise_l) / rise_p
    return plate_loss, load_loss


def calibration_rows(couplings=CALIBRATION_COUPLINGS, cases=RESIDUAL_CASES,
                     power_w: float = CALIBRATION_POWER_W) -> list:
    """What one calibration run at a known power fixes, and the number it has to be told.

    The bias section above ends by saying what would fix the unmeasurable loss coefficient: "a single
    calibration run at a known power would narrow the band the attenuation sits in". This is that run.
    It does close the band - both losses come out of the one point - but only against an assumed
    coupling, because the load's loss is read off the *difference* between the two readings and that
    difference is the coupling's share of the energy. The table sweeps the coupling, and every row
    reproduces the measured point exactly: that is the degeneracy the calibration cannot see.

    The control is the nominal coupling: at 5 W/K the fit returns the plant's own two losses and the
    readings have to be the bias section's 1.0x row.
    """
    point = calibration_point(power_w)
    rows = []
    for coupling in couplings:
        losses = calibration_fit(point, coupling)
        row = {"coupling": coupling, "plate_loss": losses[0], "load_loss": losses[1],
               "total": losses[0] + losses[1], "power_w": power_w}
        for name, channel, bias in cases:
            if channel is None or bias != 1.0:
                continue
            r = _residual_run(name, channel, bias, model_losses=losses, model_coupling=coupling)
            key = "probe" if channel == 1 else "plate"
            row[key + "_reads"] = r["difference_k"]
            row[key + "_names"] = r["named"]
            row[key + "_right"] = r["right"]
        rows.append(row)
    return rows


def calibration_table(rows) -> str:
    """The table on its own, for the page."""
    return "\n".join([ln for ln in calibration_markdown(rows).splitlines() if ln.startswith("|")])


def calibration_markdown(rows) -> str:
    import textwrap
    out = [CAL_START,
           "| the coupling it is told | the plate's loss it gives | the load's loss it gives "
           "| the total it gives | a probe +1 K reads | a plate +1 K reads |",
           "| ---: | ---: | ---: | ---: | ---: | ---: |"]
    for r in rows:
        out.append("| %.1f W/K | %.2f W/K | %.2f W/K | %.2f W/K | %+.2f K | %+.2f K |" % (
            r["coupling"], r["plate_loss"], r["load_loss"], r["total"],
            r["probe_reads"], r["plate_reads"]))
    out.append("")
    point = calibration_point(rows[0]["power_w"])
    true = [r for r in rows if abs(r["coupling"] - NOMINAL.coupling_w_per_k) < 1e-9][0]
    totals = [r["total"] for r in rows]
    reads = [r["probe_reads"] for r in rows]
    wrong = [r for r in rows if not (r["probe_right"] and r["plate_right"])]
    out.append(textwrap.fill(
        "Hold the element at %.1f W and wait: the cell settles at %.2f C on the plate and %.2f C on the "
        "load, %.1f K and %.1f K above a %.0f C room. Both channels are instrumented, so the run gives "
        "two numbers, and the load's own balance reads its loss off the difference between them - "
        "``UA_load = k_c (T_plate - T_load) / (T_load - T_amb)`` - after which the total balance gives "
        "the plate's. That is two equations and two unknowns, and it closes the band the section above "
        "left open: the row at the plant's own coupling recovers %.2f and %.2f W/K, which is the plant, "
        "and reads a one kelvin probe bias at %+.2f K and a plate bias at %+.2f K, the bias section's "
        "1.0x row to the hundredth." % (
            point["power_w"], point["plate_c"], point["load_c"], point["rise_plate_k"],
            point["rise_load_k"], point["ambient_c"], true["plate_loss"], true["load_loss"],
            true["probe_reads"], true["plate_reads"]), width=92))
    out.append("")
    out.append(textwrap.fill(
        "What it needs is the coupling, and that is the other number nobody measured. Sweep it and every "
        "row still reproduces the measured point exactly - the fit is built to - while the two losses "
        "move: the load's from %.2f to %.2f W/K and the total from %.2f to %.2f, %.0f%%, so the "
        "calibration is not wrong about the energy and is free about where it leaves. What a bias reads "
        "as moves with it, from %+.2f to %+.2f K on the probe, and %d of the %d rows name the wrong "
        "channel or neither. So the fix the Limits proposed works, and the number it has to be given is "
        "the one the file has never measured either: the coupling between the plate and the load." % (
            min(r["load_loss"] for r in rows), max(r["load_loss"] for r in rows),
            min(totals), max(totals), 100.0 * (max(totals) / min(totals) - 1.0),
            min(reads), max(reads), len(wrong), len(rows)), width=92))
    out.append("")
    out.append(textwrap.fill(
        "A second power does not separate them, and that is worth saying because it is the obvious next "
        "thing to try. At 25 W and at 60 W the point gives the same two losses to a hundredth, because "
        "the two rises stay in one ratio and the equations are the same ones rescaled. What separates a "
        "loss from a coupling is time and not level: the plate's own time constant is %.0f s and the "
        "load's is %.0f s, so a step from one power to another carries the split in the shape of its "
        "response rather than in its size. That is a different experiment, and it is not in this file." % (
            NOMINAL.plate_j_per_k / NOMINAL.plate_loss_w_per_k,
            NOMINAL.load_j_per_k / NOMINAL.load_loss_w_per_k), width=92))
    out.append("")
    off = wrong[0]
    out.append(textwrap.fill(
        "The bias section's own test says the diagnosis never names the wrong channel, only the undecided "
        "one, and the coupling sweep does not break it: the %.1f W/K row takes a one kelvin plate bias "
        "below the threshold and calls it neither, which is that same failure - the sign is intact and "
        "the magnitude is not - and it happens on a model that fits the calibration point exactly. So a "
        "calibration run buys the losses and not the diagnosis: the two things the point cannot separate "
        "are the split and the coupling, and the attenuation depends on both." % off["coupling"], width=92))
    out.append(CAL_END)
    return "\n".join(out)


if __name__ == '__main__':
    main(sys.argv[1:])
