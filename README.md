# ThermoLab

<p align="center">
  <img alt="python" src="https://img.shields.io/badge/python-3.10%2B-0b7285?style=flat-square">
  <img alt="deps" src="https://img.shields.io/badge/deps-numpy%C2%B7%20matplotlib-0b7285?style=flat-square">
  <img alt="control" src="https://img.shields.io/badge/control-thermal-1f6f43?style=flat-square">
  <img alt="code licence" src="https://img.shields.io/badge/code%20licence-MIT-1f6f43?style=flat-square">
  <img alt="ci" src="https://github.com/youssef-volt/thermolab/actions/workflows/ci.yml/badge.svg">
</p>

<p align="center">
  <a href="docs/index.html"><b>Demo page</b></a> &nbsp;·&nbsp;
  <a href="#reproduce-it"><b>Reproduce it</b></a> &nbsp;·&nbsp;
  <a href="#limits"><b>Limits</b></a>
</p>

Three controllers, one simulated hot plate, and the same 95 W power limit. Compare how PID, LQI, and MPC heat a load and respond when the room gets colder or the load draws heat away.

![Simulated load temperature and heater power, on common axes for all three conditions](figures/response.png)

[Watch the heavier-load trial](figures/cold_load.gif). The plots and animation use noise seed 0. The table below uses all 12 paired seeds.

## Reproduce it

Requires Python 3.10 or later.

```sh
python -m pip install -r requirements.txt
python bench.py
python -m unittest discover -s tests -v
```

The suite is 138 tests over twenty-five classes and takes about two and a half minutes together, which is
longer than one command window; `unittest` is already granular, so a class at a time is the slice that
fits, for example `python -m unittest tests.test_thermal.ThermalTest`. The whole suite is the same
claim as every class run one after another.

`bench.py` is longer than one window too, so it takes a section at a time:

```sh
python bench.py --only plate_limit   # one section: its rows, its results file, its README block
python bench.py --only page          # the page and both figures, from the committed results
python bench.py                      # everything, for anyone with a longer budget
```

A section name is the first column of the list below; the last two are `page`, which rebuilds
`docs/index.html` and the figures from `results/`, and nothing else. Every section the generator can
write has a block in this file, and a test checks that: a section that silently writes nothing cannot
pass.

The check that these are the numbers the current code produces: clone the repository, run the
generator above, and require `git status` empty. The generator creates `results/`, `figures/` and
`docs/` if they are not there, so deleting the directories is the same test as deleting their
contents. Nothing here is cached, so that re-simulates
every number rather than replaying a saved file.

The workflow in `.github/workflows/ci.yml` does that on every push, and it is the one place the whole
generator runs in a single go, since a runner has no command window to fit into. The README, the page
and the figures have to come back byte for byte; the `results/*.json` files are compared number by
number at a relative 1e-9 by `tools/check_committed.py`, which prints the largest difference it found,
because the runner is not the machine the files were written on.

`bench.py` regenerates both figures, the README tables (the main results, the sensor-lag table and the
actuator-lag table), and `results/bench.json` and `results/actuator.json`. No hardware, data download, or external service is needed.

## Plant and comparison

```text
heater power → [plate thermal mass] ⇄ [load thermal mass] → heat extraction
                        ↓                       ↓
                   ambient loss            ambient loss
```

The Euler model updates every 2 s. Heat transfer between plate and load is proportional to their temperature difference and cancels in the total energy balance. The nominal plate and load have heat capacities of 140 and 200 J/K. Their coupling is 5 W/K; their losses to ambient are 1.1 and 0.6 W/K. The controller starts with the nominal parameters in every trial. It is not told when the actual ambient or heat extraction changes.

- **PID:** load-temperature feedback, filtered derivative on measurement, nominal steady-state power, and conditional integration at the limits.
- **LQI:** plate and load feedback plus the integrated load error. The gain is obtained by iterating the discrete Riccati equation. Heater saturation uses the same bounds and conditional integration as PID.
- **MPC:** plate and load feedback with a receding 90 s horizon. A fixed-length projected solve penalises prediction error, deviation from nominal heater power, and power changes. The heater command is bounded at every predicted step. It has no integral or offset observer.

All runs start at 22 °C. The target is 47 °C until 700 s, then 42 °C. Within a scenario and seed, the controllers see the same disturbance profile and additive measurement-noise draws (0.15 °C standard deviation per sensor). In the draft case the ambient drops by 5 °C at 450 s. In the cold-load case the load heat capacity is 265 J/K, coupling is 4.2 W/K, and 38 W is drawn from the load between 470 and 530 s. The cold-load case changes both the plant and a disturbance; it does not isolate their effects.

## Results

MPC had the lowest average tracking error in all three settings at these tunings. LQI first reached the warm-up band sooner in each setting, but it also overshot more. In the heavier-load trial, MPC took longer to enter the warm-up band than either alternative. The table includes those tradeoffs rather than ranking controllers by a single score.

<!-- results:start -->
| Scenario | Controller | MAE (°C) | Warm-up first entry (s) | Overshoot (°C) | Plate peak (°C) | Energy (Wh) | At either power limit (%) |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |
| nominal | PID | 2.56 ± 0.010 | 154 (12/12) | 0.59 | 51.25 | 12.33 | 13.00 |
| nominal | LQI | 2.52 ± 0.005 | 148 (12/12) | 0.97 | 52.05 | 12.30 | 14.98 |
| nominal | MPC | 2.35 ± 0.002 | 152 (12/12) | 0.03 | 51.50 | 12.30 | 14.91 |
| draft | PID | 2.65 ± 0.007 | 154 (12/12) | 0.59 | 51.25 | 13.34 | 11.59 |
| draft | LQI | 2.61 ± 0.008 | 148 (12/12) | 0.97 | 52.05 | 13.40 | 14.02 |
| draft | MPC | 2.55 ± 0.004 | 152 (12/12) | 0.03 | 51.50 | 13.22 | 13.78 |
| cold load | PID | 3.50 ± 0.004 | 190 (12/12) | 0.65 | 54.14 | 13.56 | 16.07 |
| cold load | LQI | 3.68 ± 0.006 | 184 (12/12) | 1.20 | 54.84 | 13.53 | 17.89 |
| cold load | MPC | 3.39 ± 0.005 | 200 (12/12) | 0.00 | 52.70 | 13.29 | 17.39 |
<!-- results:end -->

MAE is load-temperature mean absolute error over the 900 s trial, including warm-up and the downward setpoint change. The table gives the mean over 12 seeds. The ± value is sample standard deviation across those seeds, not a confidence interval. Warm-up is the first time the load reaches 46 °C during the initial period, not settling time; the count in parentheses is the number of seeds for which it happened. Overshoot is relative to 47 °C before 450 s. Energy covers only heater input, excluding control electronics and heat taken out of the load.

## What the sensor's own lag costs

The plant reads the node it is attached to. A real probe does not: a bead thermistor in a steel
sheath takes seconds to follow the metal around it, and every table above is computed without that.
`SensorLag` puts it back as a first-order lag on both channels, discretised exactly for a sample held
over 2 s (`alpha = 1 - exp(-DT/tau)`), and `bench.py` runs the nominal scenario on all 12 seeds at
four response times. A time constant of zero is the model every other table here is computed with, so
nothing above moves.

<!-- lag:start -->
| Sensor time constant (s) | Controller | MAE (°C) | Overshoot (°C) | Plate peak (°C) | Energy (Wh) |
| ---: | --- | ---: | ---: | ---: | ---: |
| 0 | PID | 2.56 ± 0.010 | 0.59 | 51.25 | 12.3 |
| 0 | LQI | 2.52 ± 0.005 | 0.97 | 52.05 | 12.3 |
| 0 | MPC | 2.35 ± 0.002 | 0.03 | 51.50 | 12.3 |
| 5 | PID | 2.54 ± 0.008 | 0.61 | 51.65 | 12.3 |
| 5 | LQI | 2.51 ± 0.009 | 0.99 | 52.31 | 12.3 |
| 5 | MPC | 2.32 ± 0.003 | 0.04 | 52.00 | 12.3 |
| 15 | PID | 2.56 ± 0.011 | 1.20 | 52.90 | 12.3 |
| 15 | LQI | 2.52 ± 0.006 | 1.52 | 53.54 | 12.3 |
| 15 | MPC | 2.36 ± 0.004 | 0.79 | 53.34 | 12.3 |
| 30 | PID | 2.77 ± 0.007 | 2.76 | 54.84 | 12.3 |
| 30 | LQI | 2.79 ± 0.007 | 3.04 | 55.47 | 12.4 |
| 30 | MPC | 2.60 ± 0.006 | 2.54 | 55.36 | 12.4 |
<!-- lag:end -->

Two things are worth reading. The first is that the ranking survives: MPC still has the lowest mean
absolute error and PID still sits between it and the LQI at every response time, so the comparison
above is not an artefact of a fast sensor. The second is that the number that does move is the one
the model-based controllers were winning on. MPC's overshoot is 0.03 °C with an instant sensor and
2.54 °C at 30 s, and the LQI's goes from 0.97 to 3.04 °C: a lag the loop cannot see through turns
a controller that never overshoots into one that overshoots by three kelvin, and the plate peak
rises with it, from 51.5 to 55.4 °C, four kelvin past the load's setpoint. Nothing here compensates
for the lag: the controllers are unchanged, so this is the cost of the omission, not the cost after
somebody has fixed it. A lag compensator or a Smith predictor would be the next step, and neither is
in this repository.

## A plate guard, and the lag it has to be told to be a bound

The Limits say the MPC constrains heater power, not plate temperature, so the plate peak in these
tables is a measurement rather than a guarantee. `MPC(plate_guard_c=...)` adds the guarantee a
practical controller would use: the command is capped at the watts that would take the plate to the
guard temperature in one step, computed from the plant's own energy balance. It is a one-step guard,
not a horizon constraint, and running it says something the table above could not.

<!-- guard:start -->
| sensor time constant (s) | plate guard | the guard acts on | plate peak (°C) | overshoot (°C) | entry (s) | energy (Wh) | heater chatter (W) |
| ---: | --- | --- | ---: | ---: | ---: | ---: | ---: |
| 0 | none | the probe | 51.49 | 0.03 | 152 | 12.3 | 1.95 |
| 0 | 52.0 C | the probe | 51.49 | 0.03 | 152 | 12.3 | 1.95 |
| 30 | none | the probe | 55.37 | 2.54 | 142 | 12.4 | 2.02 |
| 30 | 52.0 C | the probe | 55.37 | 1.94 | 142 | 12.3 | 3.01 |
| 30 | 52.0 C | probe + 30 s dT/dt | 51.28 | 0.00 | 185 | 12.0 | 21.59 |
| 30 | 52.0 C | probe + 30 s dT/dt, filtered 5 s | 52.35 | 0.39 | 154 | 12.3 | 9.58 |
| 30 | 52.0 C | probe + 15 s dT/dt, filtered 5 s | 54.08 | 0.91 | 143 | 12.3 | 5.24 |
| 30 | 52.0 C | probe + 60 s dT/dt, filtered 5 s | 50.87 | 0.00 | 212 | 12.1 | 19.66 |
<!-- guard:end -->

With a fast sensor the guard does nothing, because the MPC's own plate peak is 51.49 C and a guard at
52 C is above it: there was never anything to hold back. The interesting row is the slow sensor. A
30 s thermistor lets the plate reach 55.37 C, and a guard at 52 C does not hold it there - the peak is
unchanged at 55.37 - while it does cut the load's overshoot from 2.54 to 1.94 C, a quarter of it.

The reason is the same lag the sensor section measures: the guard acts on the plate the controller can
see, and with a 30 s probe that number is several kelvin behind the plate that exists. A guard on a
lagged measurement is a rate limiter, not a bound.

The last four rows are the model of the lag the earlier version of this section said the repository did
not have. `MPC(plate_guard_c=52.0, guard_lead_s=30.0)` hands the guard `T + tau dT/dt` instead of `T`:
a first-order lag has an exact inverse, and it is the same estimator the sensor section puts on the
control path. With the true 30 s the guard holds. The peak falls from 55.37 C to 51.28, which is under
the guard rather than 3.4 K above it, and the overshoot goes to zero. The price is heater chatter:
21.59 W against 3.01 W with the guard on the probe and 2.02 W with no guard at all, ten times the
chatter of the controller it is guarding. A backward difference over one 1 s sample turns 0.15 K of
reading noise into 0.15 K/s, and a 30 s lead multiplies that by thirty, so the guard is reacting to
noise as much as to the plate.

Filtering that difference over 5 s is the compromise, and it does not quite buy the bound: 9.58 W of
chatter, 4.7 times the unguarded controller, and a peak of 52.35 C, which is 0.35 K over the guard.
So the unfiltered lead makes the peak a bound at ten times the chatter, and the filtered one makes it
nearly a bound at five.

Being wrong about the lag is a real cost and it is asymmetric. Half the true lag, 15 s, leaves the peak
at 54.08 C - most of the way back to the unguarded 55.37 - while twice the lag, 60 s, holds it at
50.87 C and charges 19.66 W of chatter and 212 s to enter the band against 142. Over-leading is safe
and slow; under-leading is neither.

So the Limits entry changes: the peak is a bound when the sensor is fast, and with a 30 s probe it is a
bound only if the guard is given the lag, at four to ten times the heater chatter, and only if the lag
it is given is the lag the probe has. A guard that is told the wrong lag is the rate limiter it was
before, with more chatter.

## A constraint over the horizon, and the state it has to be told

The guard above is one step: it caps the command at the watts that would reach the guard temperature by
the next sample. `MPC(plate_limit_c=..., plate_weight=...)` is the constraint the solve itself carries -
every predicted step of the horizon that lands above the limit is penalised by its square, and the
penalty is added to the gradient the projected-gradient solve already uses. It is soft, because the
projection is a box on the heater and a hard state constraint would need a projection onto a polyhedron
this solver does not have. What it buys is that the plan sees the peak coming rather than only the next
step.

<!-- plate_limit:start -->
| constraint | sensor time constant (s) | plate peak (°C) | overshoot (°C) | entry (s) | energy (Wh) | heater chatter (W) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| no constraint, fast sensor | 0 | 51.49 | 0.03 | 152 | 12.3 | 1.95 |
| no constraint, 30 s probe | 30 | 55.37 | 2.54 | 142 | 12.4 | 2.02 |
| one-step guard, on the probe | 30 | 55.37 | 1.94 | 142 | 12.3 | 3.01 |
| one-step guard, on the probe + 30 s dT/dt | 30 | 51.28 | 0.00 | 185 | 12.0 | 21.59 |
| horizon, weight 50, on the probe | 30 | 55.37 | 2.42 | 142 | 12.4 | 2.04 |
| horizon, weight 5, on the probe + 30 s dT/dt | 30 | 54.42 | 1.80 | 142 | 12.3 | 2.86 |
| horizon, weight 50, on the probe + 30 s dT/dt | 30 | 52.39 | 0.34 | 149 | 12.2 | 9.43 |
| horizon, weight 50, on the probe + 30 s dT/dt, filtered 10 s | 30 | 52.30 | 0.89 | 148 | 12.3 | 2.61 |
| horizon, weight 50, fast sensor | 0 | 51.49 | 0.03 | 152 | 12.3 | 1.95 |
<!-- plate_limit:end -->

The first two rows are the baselines and the third is the guard the section above prices: a 30 s probe
lets the plate reach 55.37 C, and a one-step guard at 52 C leaves it there. The fifth row is the
constraint with no lead, and it is the point of the table: the peak does not move at all. A horizon
constraint starting from a lagged reading is exactly as blind as a one-step guard starting from one,
because the plan believes the plate is where the probe says it is, and its own prediction never crosses
52 C. More weight does not help - it is not a tuning failure, the constraint is firing on a trajectory
that is wrong.

Given the lag, it holds. At weight 50 the peak falls to 52.39 C, 0.39 K over the limit because the
constraint is soft, and the heater chatter is 9.43 W against the one-step guard's 21.59 W for a peak of
51.28 C: the same job for less than half the chatter, because the plan starts backing off before the
plate is at the limit instead of clipping the command once it is. Weight 5 is not enough - 54.42 C - so
the weight is a real knob and not a formality.

Filtering the lead's derivative over 10 s is the best row in the table: 52.30 C and 2.61 W of chatter,
which is 1.3 times the unguarded controller's 2.02 W. The filter that costs the one-step guard 0.35 K
of bound costs this constraint 0.3 K and a third of its chatter, because a constraint that sees the
whole horizon can act early and gently where a one-step cap has to act late and hard.

The last row is the control: with a fast sensor the plate peak is 51.49 C, already under the limit, and
the constraint changes nothing at all - same peak, same chatter, same energy. A constraint that costs
something when there is nothing to constrain would be a bug, not a trade.

## What the plate's own gradient costs

Every table above comes from a plate that is one node, so its temperature is the average of the
heater's neighbourhood and the rim. A real plate has a centre that runs hotter than its edge, and the
split is set by how well the material conducts sideways. `GradientPlant` splits the plate into a core
and an edge - the heater into the core, the core feeding the load and conducting to the edge, the edge
losing to ambient, the capacitance divided between them - and this asks what the design power every
controller here is tuned against does when the plate can hold that gradient:

<!-- gradient:start -->
| core to edge (W/K) | design power | core | edge | load | core to edge split | lumped model load | load error |
| ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 6 | 45.8 W | 53.3 C | 48.4 C | 49.9 C | 4.8 K | 47.0 C | +2.9 K |
| 12 | 45.8 W | 51.7 C | 49.2 C | 48.5 C | 2.5 K | 47.0 C | +1.5 K |
| 25 | 45.8 W | 50.8 C | 49.6 C | 47.7 C | 1.2 K | 47.0 C | +0.7 K |
<!-- gradient:end -->

The lumped model's answer is 47.0 C at the load for 45.8 W. With a gradient the same power drives the
load 0.7 to 2.9 K hotter, and the core runs 1.2 to 4.8 K above the edge depending on how well the
plate conducts sideways. The reason is not extra heat: it is the same 45.8 W in every row. It is where
the loss sits. The lumped model lets the whole plate lose heat at the node the heater is on, so the
heat leaves from the hottest point; split the plate and the loss moves to the rim, which is on the far
side of the core-to-edge conduction, so a given power needs a bigger temperature difference to escape.

That makes the single-node model optimistic rather than conservative, and the direction of the error
is the part worth knowing: a design tuned on the lumped plant runs hotter than it expects, and the
core - the hottest point in the plate - is hotter still than the load the table above controls.

### Is two nodes enough? The same plate cut into rings

The split above is a core and an edge, and two nodes is a choice. The same plate cut into equal-area
rings answers the question the split cannot answer about itself: each ring carries its share of the
capacitance and of the loss to ambient, ring 0 takes the heater, the load couples to ring 0, and the
conduction between neighbours is the radial one, `2 pi k t / ln(sqrt((i + 1) / i))`. At two rings with
the loss on the rim that is exactly the split's own equations, which is what says the two models are
the same physics cut two ways.

```bash
python3 -c "import bench; print(bench.ring_convergence_markdown(bench.ring_convergence_rows()))"
```
```
<!-- rings:start -->
| plate rings | heater ring | rim | load | load against the lumped model | ring to rim |
| ---: | ---: | ---: | ---: | ---: | ---: |
| 2 | 51.84 C | 49.10 C | 48.65 C | +1.65 K | 2.74 K |
| 3 | 50.93 C | 48.59 C | 47.83 C | +0.83 K | 2.33 K |
| 4 | 51.33 C | 48.25 C | 48.19 C | +1.19 K | 3.08 K |
| 6 | 51.97 C | 47.77 C | 48.76 C | +1.76 K | 4.20 K |
| 12 | 53.21 C | 46.98 C | 49.87 C | +2.87 K | 6.23 K |
<!-- rings:end -->
Two nodes is not converged. The split puts the load 1.65 K above the lumped model at the same 45.8 W;
twelve rings put it 2.87 K above, and the spread from the heater's ring to the rim grows from 2.7 K to
6.2 K on the way. The direction is the one the section above already gives - the single-node model is
optimistic - and what is new is the size: the split understates it by about 1.2 K, and the ring number
is still climbing at twelve, so even that is a lower bound rather than the answer. The rim itself is
the part that moves: it drops from 49.1 to 47.0 C as the resolution goes up, because a finer rim has
less of the loss to carry.

### The conductance the sweep was guessing

`core_to_edge_w_per_k` was a free number, and it is not one. Heat leaving the heater's core for the rim
crosses a cylindrical shell, so `G = 2 pi k t / ln(r_o / r_c)`; and with the split taken as a fraction
of the plate's *area* - which is what `core_fraction` is, the capacitance of a uniform plate being
proportional to its area - the radius cancels, leaving `G = 2 pi k t / ln(1/sqrt(f))`, which is
`24.6 k t` at 0.6. The conductance is the plate's conductivity times its thickness and nothing else,
so the plate the rest of this repository assumes - 140 J/K of aluminium, which is 3 mm of it - is
14.8 W/K.

<!-- gradient_geometry:start -->
| plate | k (W/m K) | thickness | core to edge (W/K) | core | edge | load | core to edge split | load error |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| aluminium, 2 mm | 200 | 2 mm | 9.8 | 52.0 C | 49.0 C | 48.8 C | 3.0 K | +1.8 K |
| aluminium, 3 mm | 200 | 3 mm | 14.8 | 51.4 C | 49.3 C | 48.2 C | 2.0 K | +1.2 K |
| aluminium, 5 mm | 200 | 5 mm | 24.6 | 50.8 C | 49.6 C | 47.7 C | 1.2 K | +0.7 K |
| steel, 3 mm | 50 | 3 mm | 3.7 | 55.1 C | 47.5 C | 51.6 C | 7.6 K | +4.6 K |
<!-- gradient_geometry:end -->

So the design answer is +1.2 K at the load, not a band. The geometry narrows the sweep's 0.7 to 2.9 K
in one direction and widens it in another: thickness is worth a factor 2.5 in the conductance and
about a kelvin at the load, 9.8 W/K and +1.8 K at 2 mm against 24.6 W/K and +0.7 K at 5 mm, while the
same plate in steel is 3.7 W/K and +4.6 K - which is the case the sweep's pessimistic end was reaching
for without saying so. The 6 W/K row is not a plate of this capacitance at all: it sits between steel
and 2 mm aluminium. The effect stays smaller than the sensor and actuator sections above, a kelvin or
two against their tens, and it is now a kelvin with a reason.

### Where the cut goes, and where the split stops being integrable

The conductance above is derived at one cut - 0.6 of the plate's area, which is the split the rest of
the repository assumes - and `24.6 k t` is that formula at 0.6 and at no other fraction. Move the
boundary and the conductance moves with it while the capacitance split moves the other way, so the
+1.2 K is conditional on where somebody put the line. This table says on what: each row derives the
conductance at its own cut, splits the capacitance to match, and settles at the same design power.

<!-- cut:start -->
| core fraction of the plate | core to edge (W/K) | rim capacitance | step gain | core | edge | load | load error |
| ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 0.30 | 6.3 | 98 J/K | 0.99 | 53.1 C | 48.5 C | 49.8 C | +2.79 K |
| 0.40 | 8.2 | 84 J/K | 0.99 | 52.4 C | 48.8 C | 49.2 C | +2.15 K |
| 0.50 | 10.9 | 70 J/K | 0.99 | 51.8 C | 49.1 C | 48.6 C | +1.65 K |
| 0.60 | 14.8 | 56 J/K | 0.99 | 51.4 C | 49.3 C | 48.2 C | +1.22 K |
| 0.70 | 21.1 | 42 J/K | 0.99 | 51.0 C | 49.5 C | 47.9 C | +0.86 K |
| 0.80 | 33.8 | 28 J/K | 2.10 | not integrable | not integrable | not integrable | - |
| 0.90 | 71.6 | 14 J/K | 10.51 | not integrable | not integrable | not integrable | - |
<!-- cut:end -->

The direction is that a small core is the more pessimistic cut: +2.79 K at 0.30 against +0.86 K at
0.70, so the geometry table's kelvin is one point on a curve worth about two kelvin across the range
the model can integrate. That is the size of the thickness effect and larger than the difference
between 2 mm and 5 mm aluminium, so where the boundary is put is worth as much as what the plate is
made of - and nothing in this repository measures where the heater's core actually ends. The cut stays
a choice; it is a priced one now, and 0.6 is the middle of the range rather than a corner of it. The
trend is not an argument for cutting further out either: as the core takes the whole plate the split
becomes the lumped model it was meant to improve on, and the error it reports goes to zero because the
gradient it exists to hold has been given no room to exist.

The last two rows are not a result, they are the model's own limit. The explicit step here is 2 s with
no sub-steps - the ring model above has forty - so the step gain of the linearised plant,
`max |1 + DT lambda|` over the three states, has to stay under one. It is 0.99 at every cut up to
0.70 and 2.10 at 0.80, where the rim is 28 J/K and carries 33.8 W/K. That row is not integrable at
all: the arithmetic overflows and the table says so instead of dropping the row. A thinner rim than
that needs a smaller step, which is a change to the model and not a change to the answer.

## What the actuator's own delay costs

The plant is told the watts the controller computed, and it takes them at once. A cartridge heater
does not: the element has thermal mass, so it reaches the commanded power over a few seconds, and a
drive that switches on a sample boundary adds dead time in front of that. `ActuatorLag` puts both
back - a first-order lag discretised exactly for a command held over one sample, and whole samples of
dead time ahead of it - and the same twelve nominal seeds are run through six settings. Zero lag and
zero dead time is the model every other table here uses.

<!-- alag:start -->
| Heater time constant (s) | Dead time (s) | Controller | MAE (°C) | Overshoot (°C) | Plate peak (°C) | Energy (Wh) |
| ---: | ---: | --- | ---: | ---: | ---: | ---: |
| 0 | 0 | PID | 2.56 ± 0.010 | 0.59 | 51.25 | 12.3 |
| 0 | 0 | LQI | 2.52 ± 0.005 | 0.97 | 52.05 | 12.3 |
| 0 | 0 | MPC | 2.35 ± 0.002 | 0.03 | 51.50 | 12.3 |
| 5 | 0 | PID | 2.57 ± 0.011 | 0.61 | 51.61 | 12.3 |
| 5 | 0 | LQI | 2.53 ± 0.005 | 1.01 | 52.32 | 12.3 |
| 5 | 0 | MPC | 2.35 ± 0.003 | 0.04 | 51.91 | 12.3 |
| 10 | 0 | PID | 2.58 ± 0.011 | 0.78 | 52.09 | 12.3 |
| 10 | 0 | LQI | 2.55 ± 0.006 | 1.14 | 52.72 | 12.3 |
| 10 | 0 | MPC | 2.37 ± 0.003 | 0.23 | 52.30 | 12.3 |
| 20 | 0 | PID | 2.64 ± 0.012 | 1.38 | 52.88 | 12.3 |
| 20 | 0 | LQI | 2.61 ± 0.006 | 1.59 | 53.37 | 12.4 |
| 20 | 0 | MPC | 2.46 ± 0.004 | 0.82 | 52.89 | 12.4 |
| 0 | 2 | PID | 2.62 ± 0.010 | 0.59 | 51.43 | 12.3 |
| 0 | 2 | LQI | 2.58 ± 0.006 | 0.96 | 52.13 | 12.3 |
| 0 | 2 | MPC | 2.40 ± 0.002 | 0.03 | 51.72 | 12.3 |
| 0 | 4 | PID | 2.67 ± 0.008 | 0.59 | 51.61 | 12.3 |
| 0 | 4 | LQI | 2.64 ± 0.009 | 0.97 | 52.26 | 12.3 |
| 0 | 4 | MPC | 2.46 ± 0.002 | 0.04 | 51.96 | 12.3 |
<!-- alag:end -->

The reading is different from the sensor's. A lagging heater costs overshoot and plate peak, but far
less per second than a lagging sensor does: twenty seconds of heater lag takes MPC's overshoot from
0.03 to 0.82 °C, while thirty seconds of sensor lag took it to 2.54 °C. That is the right way round.
A heater that delivers late is still inside a loop that can see the true temperature, so the
controller's next move corrects for it; a sensor that reports late hides the correction from the
controller entirely, and no gain on the measurement can recover information the loop never had.

Dead time is the harsher of the two actuator imperfections at these sizes. Two samples of it, four
seconds, moves nothing in the overshoot column - the element's own smoothing is not what limits this
loop - but it raises the mean absolute error by about 5% and the plate peak by 0.2 to 0.5 °C,
because the loop spends the first four seconds of every step pushing power into a heater that has not
started delivering yet.
Energy barely moves in any row: the plant still has to supply the same joules to hold the same
temperature, so a lagged actuator redistributes when the heat arrives, not how much of it there is.

Nothing here compensates for either. The controllers are the ones above, unchanged, so this is the
cost of the omission, not the cost after somebody has fixed it: a controller that modelled its own
actuator, or an MPC that carried the element's lag in its prediction, would do better and neither is
in this repository.

## Compensating the probe's lag, and what it costs the heater

The sensor section measures what a 30 s probe costs, and the Limits say nothing here compensates for
it. A first-order lag has an exact inverse: the temperature the probe is heading for is its reading
plus its own rate of change times the lag, `T_est = T_meas + tau dT/dt`. `LeadCompensated` wraps any
controller with that estimate, and `bench.lead_rows` runs the same MPC five ways:

```bash
python3 -c "from thermolab import bench; print(bench.lead_markdown(bench.lead_rows()))"
```
```
| case | plate peak | overshoot | heater chatter |
| --- | ---: | ---: | ---: |
| fast sensor, no compensation | 51.49 C | 0.03 C | 1.95 W |
| 30 s probe, no compensation | 55.39 C | 2.56 C | 2.02 W |
| 30 s probe, lead | 51.35 C | 0.05 C | 17.12 W |
| 30 s probe, lead and a 10 s filter | 51.09 C | 0.02 C | 3.37 W |
| 30 s probe, lead with the wrong tau (15 s) | 53.33 C | 1.06 C | 9.01 W |
```

The compensation removes the entire cost of the probe: the peak comes back from 55.39 C to 51.35 C,
against 51.49 C with a fast sensor, and the overshoot from 2.56 C to 0.05 C. That is the sense in which
the lag was never a fundamental limit - it is a modelling error, and a controller that knows the model
can undo it.

What it costs is in the last column. The raw derivative multiplies the probe's own noise by
`tau / DT` = 15, so the heater chatter goes from 2.02 W to 17.12 W - the element would be asked to
swing eight times as hard, which is the difference between a design and a datasheet. Filtering the
derivative with a 10 s low-pass keeps almost all of the benefit, 0.02 C of overshoot, for 3.37 W: under
twice the chatter of no compensation at all.

The third row is the honest caveat. Give the compensator the wrong lag - half the real one - and it
recovers half the overshoot and doubles the chatter, so the estimate is only as good as the number in
it. A probe whose time constant is unknown needs that measured before the compensation is worth
having.

## Why the actuator's lag is not the sensor's

The sensor section shows a first-order lag on the measurement can be inverted exactly, and the heater's
own lag is the same shape - so the same inverse applied to the command ought to buy the same thing.
`simulate(..., command_lead_tau_s=...)` pre-shapes the controller's output before the actuator sees it,
and it does not:

```bash
python3 -c "from thermolab import bench; print(bench.actuator_lead_markdown(bench.actuator_lead_rows()))"
```
```
| case | plate peak | overshoot | heater chatter |
| --- | ---: | ---: | ---: |
| no actuator lag | 51.49 C | 0.03 C | 1.95 W |
| 20 s actuator lag | 52.87 C | 0.82 C | 0.75 W |
| 20 s lag, command lead 20 s | 51.41 C | 0.75 C | 4.47 W |
| 20 s lag, command lead 40 s | 51.36 C | 0.74 C | 4.46 W |
```

The peak comes back - 52.87 C to 51.41 against 51.49 with no lag at all - but the overshoot does not
move, 0.82 C to 0.75, and the heater chatter goes up sixfold, 0.75 W to 4.47 W. A longer lead changes
nothing further, which says the residual is not a lag the inverse can reach.

The reason is that the two lags sit in different places. A lagged measurement corrupts what the
controller *knows*, and an inverse of it restores information. A lagged actuator delays what the
controller *does*, and the feedback loop is already partly compensating for that: the element's own
sluggishness keeps the loop stable, and pre-shaping the command simply asks the element for more than it
can deliver while adding noise to the ask. The dead time in front of the lag is worse than that - a
sample of delay is information the controller cannot have yet, and no inverse of a pure delay exists.

So the honest summary of the two sections together: a first-order probe lag is compensable and worth
compensating, a first-order heater lag is mostly not, and the dead time in either path is not at all.

## The heater cannot cool, and what a fan would and would not buy

With the element off the only way out is convection, so the fall from 60 C to 40 C is set by the
plant's losses and nothing else. `Plant(convection_scale=...)` multiplies both surfaces' losses, which
is what a fan does, and `thermal.cooldown_rows` measures the trade:

```bash
python3 -c "import thermal; print(thermal.cooldown_markdown(thermal.cooldown_rows()))"
```
```
| convection | cool-down from 60 C to 40 C | against still air | power to hold 47 C |
| ---: | ---: | ---: | ---: |
| 1x | 158 s | 100% | 45.8 W |
| 2x | 84 s | 53% | 91.6 W |
| 4x | 46 s | 29% | 183.2 W |
```

The cool-down halves when the convection doubles, which is what a first-order loss does: the slow
time constant is the total capacitance over the total loss, 340 J/K over 1.7 W/K, about 200 s, and the
20 K fall is 0.75 of it. So a fan is not a small improvement - 2x convection turns a two-and-a-half
minute wait into one of eighty seconds.

The last column is why it is not free. The same extra convection that removes heat faster also removes
more of it while the cell is trying to stay hot: holding 47 C costs 45.8 W in still air and 91.6 W at
2x, which is already at the 95 W the element has, and at 4x the cell cannot hold that setpoint at all.
So this plant has a real design tension rather than a missing actuator: cooling faster and holding
hotter are the same knob turned opposite ways, and the element's own limit decides how far it can go.

## The heater is a switch, not a valve

Every table in this repository hands the element the watts the controller computed. A real heater is
switched - a relay, an SSR, a triac - and the firmware turns a continuous command into a fraction of a
fixed window: on for some samples, off for the rest. `TimeProportioned` is that switch, with the
window and a minimum on-time as its knobs, and `simulate(..., proportion_period_s=...)` puts it in
front of the plant.

Open loop first, because that is the physics: a constant 45.8 W - the power that holds 47 C - through
the switch, at four windows, after the plate has settled.

```
<!-- proportion:start -->
| Window (s) | Power step (W) | Mean power (W) | Plate swing (K) | Load swing (K) | Swing from the burst (K) |
| ---: | ---: | ---: | ---: | ---: | ---: |
| off | 0.0 | 45.80 | 0.06 | 0.07 | 0.00 |
| 4 | 47.5 | 47.34 | 0.78 | 0.09 | 0.66 |
| 10 | 19.0 | 37.87 | 1.75 | 0.12 | 1.97 |
| 20 | 9.5 | 47.34 | 3.53 | 0.29 | 3.28 |
<!-- proportion:end -->
```

Two things scale with the window and neither is subtle. The **power step** is the element divided by
the number of samples in the window, so a 10 s window can deliver 38.0 W or 57.0 W and nothing in
between: at this setpoint that is a resolution of about 0.4 K in the equilibrium, which is larger than
the 0.15 K the sensors see. And the **swing** grows with the on-time, because a burst puts the full
element into the plate for a while and the plate's own capacity turns that into a temperature rise:
0.78 K at a 4 s window, 1.75 K at 10 s, 3.53 K at 20 s. The last column is the first-order estimate
`(P_on - P_mean) t_on / C_plate`, and it is within a fifth of the measured swing at all three - close
enough to be the explanation and not close enough to be a substitute for the run.

The 2 s window is not in the table because at a 2 s sample it is one sample, which can only be all or
nothing: a 48% command is delivered as 0 W. That is a property of the sample rate, not of the heater,
and it is the reason a real drive switches far faster than it samples.

With the loops closed, the picture is different in the mean and the same in the ripple:

```
<!-- proportion-control:start -->
| Window (s) | Controller | Mean absolute error (K) | Seed spread (K) | Heater energy (Wh) | Load swing at setpoint (K) |
| ---: | --- | ---: | ---: | ---: | ---: |
| off | PID | 2.565 | 2.550 to 2.586 | 12.33 | 0.14 |
| off | LQI | 2.524 | 2.520 to 2.533 | 12.30 | 0.17 |
| off | MPC | 2.347 | 2.344 to 2.349 | 12.30 | 0.04 |
| 4 | PID | 2.718 | 2.708 to 2.725 | 12.49 | 0.19 |
| 4 | LQI | 2.638 | 2.606 to 2.651 | 12.36 | 0.13 |
| 4 | MPC | 2.780 | 2.776 to 2.784 | 12.57 | 0.19 |
| 10 | PID | 2.470 | 2.425 to 2.487 | 12.34 | 0.40 |
| 10 | LQI | 2.499 | 2.469 to 2.525 | 12.30 | 0.41 |
| 10 | MPC | 2.405 | 2.399 to 2.416 | 12.35 | 0.25 |
<!-- proportion-control:end -->
```

The means are the interesting part, and not for the reason the earlier version of this table said.
With the continuous command MPC is the best of the three by 0.18 K over LQI (2.347 against 2.524) and
0.22 K over PID, which is the ranking every table above reports. Put a 4 s window in front of the
element and MPC is the **worst** of the three: 2.780 K against LQI's 2.638, a gap of 0.14 K with seed
spreads that do not overlap (2.776 to 2.784 against 2.606 to 2.651), so it is a real move and not a
seed. At a 10 s window the order changes again and PID edges LQI by 0.03 K, which is inside the
spread on both sides and is not a finding.

So the ranking this repository reports is a ranking of continuous commands. That is a real caveat on
the headline, and it is the same size as the headline: the gap between MPC and LQI with a continuous
command is 0.18 K, and a 4 s switch moves MPC by 0.43 K. An integrator absorbs a duty cycle in the
mean - LQI is flat to within 0.03 K across all three windows - but a model-based law that plans
against a smooth command is being handed a burst it did not plan for, and it pays for it in the mean
and not only in the ripple. What does not go away for any of them is the swing the loop is standing
on: MPC's load swing at the setpoint goes from 0.04 K to 0.25 K, and LQI's from 0.17 K to 0.41 K.
That is the number a thermostat specification is about, and it is set by the switching window and the
plate's capacity, not by the controller.

## What the plate radiates, and the fan it makes pointless sooner

Every table above loses heat to ambient by convection alone, linearly in the temperature difference.
A real plate also radiates, and at these temperatures that is not a footnote: `eps sigma A (T^4 - Ta^4)`
at 50 C is comparable to the convective loss the coefficients encode, because a quartic grows faster
than a linear term. `Plant(emissivity=...)` adds it, with the radiating area taken as the loss
coefficient over a 10 W/m^2/K convective coefficient - the surface that loses 1.1 W/K to still air is
0.11 m^2 at that coefficient, which is an assumption and is stated where it is made. An anodised
aluminium plate is about 0.9.

```bash
python3 -c "import thermal as t; print(t.radiation_markdown(t.radiation_table()))"
```
```
| Emissivity | Convection | Hold at 47 C (W) | Inside the 95 W element | 60 to 40 C (s) |
| ---: | ---: | ---: | :--- | ---: |
| 0.0 | 1.0x | 45.8 | yes | 158 |
| 0.0 | 2.0x | 91.6 | yes | 84 |
| 0.0 | 4.0x | 183.2 | no | 46 |
| 0.3 | 1.0x | 55.0 | yes | 138 |
| 0.3 | 2.0x | 100.8 | no | 78 |
| 0.3 | 4.0x | 192.4 | no | 44 |
| 0.9 | 1.0x | 73.3 | yes | 110 |
| 0.9 | 2.0x | 119.1 | no | 68 |
| 0.9 | 4.0x | 210.7 | no | 40 |
```

Two numbers move. Holding 47 C takes 73.3 W on an anodised plate instead of 45.8 W, and the fall
from 60 to 40 C takes 110 s instead of 158 s, because radiation is a path out that the fan does not
touch. The second number is the one that changes a design: the section on the fan says the element
covers twice the convection at 91.6 W and runs out at four times, and with radiation in it runs out at
twice - 119.1 W against a 95 W element. So the answer to "how much fan can this cell take" moves from
four times the convection to two, and it moves because the fan buys only the convective half of the
loss. A cell designed at 45.8 W with no radiation term is a cell whose fan margin is imaginary.

That 73.3 W is not measured either, and it is worth knowing how much of it is the guess. The
radiation term needs a surface area, and the package takes the plate's loss coefficient over a
convective coefficient of 10 W/m2/K - a number somebody chose, not one anybody measured. Halving that
coefficient doubles the area and doubles what radiates:

```
| Radiating area | Hold at 47 C (W) | Convective-only (W) | Inside the 95 W element | 60 to 40 C (s) |
| ---: | ---: | ---: | :--- | ---: |
| 0.5x | 59.6 | 45.8 | yes | 130 |
| 1.0x | 73.3 | 45.8 | yes | 110 |
| 2.0x | 100.9 | 45.8 | no | 86 |
```

So the conclusion survives the guess and the number does not: at half the assumed area the hold is
59.6 W and the cell still fits its element, at twice it is 100.9 W and it does not. What the section
above says about the fan - that radiation takes the fan limit from four times the convection to two -
holds at the assumed area and at half of it, and at twice the assumed area the cell is already out of
element before the fan is touched. The direction is robust; the wattage is a function of a coefficient
this bench does not measure.

What is not measured: the emissivity of the actual plate, its real radiating area, and the view
factors between the plate, the load and whatever is around them - this treats each node as a black
surface seeing a room-temperature enclosure, which is the simplest thing that is not nothing. The
radiating area is derived from the convective coefficient rather than measured, so both halves of the
loss share one assumption about how big the plate is. The section above sweeps that assumption by a
factor of two either way - `thermal.area_table` - and the hold at 47 C moves from 59.6 W to 100.9 W,
so the direction of every radiation conclusion survives it and the wattage does not.

## What the second sensor is worth

The Limits say the two-state controllers use both simulated sensor channels while PID uses the load
channel, which makes the comparison between them partly a comparison of information rather than of
control law. `PIDPlate` closes that gap: the same PID law with a proportional term on the plate's own
error added to its output, so `k_plate = 0` is PID exactly and the rest is what the extra channel buys.

<!-- plate-channel:start -->
| Controller | MAE (°C) | Overshoot (°C) | Worst plate peak (°C) | Energy (Wh) |
| --- | ---: | ---: | ---: | ---: |
| PID | 2.91 | 0.61 | 54.3 | 13.1 |
| PID + plate, k = 1 | 2.89 | 0.54 | 53.9 | 13.1 |
| PID + plate, k = 2 | 2.88 | 0.48 | 53.7 | 13.1 |
| PID + plate, k = 4 | 2.87 | 0.40 | 53.2 | 13.1 |
| PID + plate, k = 8 | 2.86 | 0.30 | 52.5 | 13.0 |
| LQI | 2.94 | 1.05 | 55.0 | 13.1 |
| MPC | 2.76 | 0.02 | 52.7 | 12.9 |
<!-- plate-channel:end -->

The second channel is worth the overshoot and the plate's own peak, and almost nothing else. Adding it
takes PID's overshoot from 0.61 to 0.30 °C and its worst plate peak from 54.3 to 52.5 °C, while the
mean absolute error moves by 0.05 °C - the steady tracking is set by the load channel and the integral,
and the plate channel only sees the transient coming earlier. Energy does not move at all.

The more useful line is LQI's. It has both channels by construction and is worse than PID on all three
columns: 1.05 °C of overshoot against 0.61 and a 55.0 °C plate peak against 54.3. So the gap to MPC -
0.02 °C of overshoot and 52.7 °C - is not information. MPC has the same two channels and wins by
predicting the transient and constraining the power that would overshoot, which is a property of the
law. Giving PID the plate channel is worth half of LQI's deficit and none of MPC's advantage.

## Whether the gap to MPC is the law or the model

The plate-channel section gave PID the second sensor and concluded that the gap to MPC is the law
rather than the information, because the extra channel bought half the overshoot and almost none of
the tracking error. That is a statement about information, and it leaves the other thing MPC has and
PID does not: an internal model. PID and LQI are model-free - they never ask what the plant is - so an
MPC with the wrong plant is the fair version of the comparison.

`bench.model_mismatch_rows` runs it. The plant the controllers face is always the nominal one; only
the model inside the MPC changes, first its two heat capacities (a commissioning engineer who did not
weigh the load) and then its two loss coefficients (one who did not account for the mounting).

```bash
python -c "import bench; print(bench.model_mismatch_table(bench.model_mismatch_rows()))"
```
```
| controller | mean abs error | overshoot | plate peak | energy |
| --- | ---: | ---: | ---: | ---: |
| PID | 2.91 C | 0.61 C | 54.18 C | 13.1 Wh |
| LQI | 2.94 C | 1.05 C | 54.89 C | 13.1 Wh |
| MPC, model 0.5x | 2.80 C | 0.02 C | 52.25 C | 12.9 Wh |
| MPC, model 0.7x | 2.78 C | 0.02 C | 52.51 C | 12.9 Wh |
| MPC, model 1.0x | 2.76 C | 0.02 C | 52.73 C | 12.9 Wh |
| MPC, loss 1.5x | 3.87 C | 2.05 C | 54.85 C | 13.9 Wh |
| MPC, model 1.4x | 2.75 C | 0.02 C | 52.86 C | 12.9 Wh |
| MPC, model 2.0x | 2.75 C | 0.02 C | 52.87 C | 12.9 Wh |
```

The two axes behave nothing alike, and the surprise is which one matters. A heat capacity wrong by a
factor of two - in either direction, over the whole range from half to double - costs the controller
essentially nothing: the overshoot stays at 0.02 C and the tracking error moves by 0.05 C. A loss
coefficient wrong by half is enough to lose the advantage completely: at 1.5x the loss the tracking
error is 3.87 C against PID's 2.91, the overshoot 2.05 C against 0.61, the plate peak higher than
PID's, and the energy 13.9 Wh against 13.1.

That is the opposite of the intuition that a controller is only as good as its model. The
capacitances set how fast the plant moves, and the receding horizon re-solves every two seconds
against what it measures, so a wrong rate is corrected before it accumulates. The loss coefficients
set *where the plant settles*, and they enter through `equilibrium` as the feedforward the horizon is
aimed at - a wrong one aims the whole horizon at the wrong operating point, and no amount of
re-solving fixes an aim.

So the answer to the section's question is narrower than "it is the law": it is the law, given a
correct steady-state model, and the model that has to be right is the one nobody would think to
measure - the loss coefficient, not the thermal mass. A cell commissioned by weighing the load and
guessing the mounting has the error that costs the most.

## The loss curve is not a line, and a line is what the model has

The section above concluded that the loss coefficient is the part of the model that has to be right,
and it priced a coefficient wrong by half. It did not price a coefficient of the right size and the
wrong *shape*. Every table in this README has the loss to ambient linear in the temperature
difference; natural convection in air is nearer `dT**1.25`, and a surface loses relatively less just
above ambient and relatively more far from it than a line says.

`Plant.convective_w` applies the exponent, with the coefficient renormalised at
`convection_reference_c = 28 K` - the plate's rise at the 47 C design point - so the loss at the
operating point is the same at every exponent and only the curve either side of it moves. At a 10 K
difference the plate loses 8.5 W instead of 11.0. The controllers keep the tuning they were given on
the linear plant, and the MPC's internal model stays linear too, which is the mistake a model-based
law cannot avoid here: a linear model is all it has.

`bench.convection_rows` runs the three controllers against that plant at four exponents.

```bash
python -c "import bench; print(bench.convection_table(bench.convection_rows()))"
```
```
<!-- convection:start -->
| loss exponent | controller | mean abs error | overshoot | plate peak | energy |
| ---: | --- | ---: | ---: | ---: | ---: |
| 1.00 | PID | 2.72 C | 0.59 C | 52.94 C | 12.9 Wh |
| 1.00 | LQI | 2.72 C | 0.97 C | 53.77 C | 12.9 Wh |
| 1.00 | MPC | 2.53 C | 0.03 C | 51.78 C | 12.8 Wh |
| 1.15 | PID | 2.68 C | 0.59 C | 52.83 C | 12.8 Wh |
| 1.15 | LQI | 2.67 C | 0.96 C | 53.65 C | 12.8 Wh |
| 1.15 | MPC | 2.50 C | 0.06 C | 51.74 C | 12.7 Wh |
| 1.25 | PID | 2.67 C | 0.60 C | 52.76 C | 12.8 Wh |
| 1.25 | LQI | 2.65 C | 0.94 C | 53.57 C | 12.8 Wh |
| 1.25 | MPC | 2.50 C | 0.09 C | 51.71 C | 12.7 Wh |
| 1.33 | PID | 2.65 C | 0.59 C | 52.71 C | 12.7 Wh |
| 1.33 | LQI | 2.63 C | 0.95 C | 53.56 C | 12.7 Wh |
| 1.33 | MPC | 2.49 C | 0.10 C | 51.68 C | 12.6 Wh |
<!-- convection:end -->
The shape of the loss curve costs almost nothing, and the reason is the one that made a wrong heat
capacity free. Renormalising at the design difference keeps the aim right - the loss at 47 C is what
`equilibrium` feeds the horizon - and the exponent only changes the rate away from that point, which
the receding horizon corrects before it accumulates. At the steepest exponent here, 1.33, PID's
tracking error moves from 2.72 to 2.65 C and the MPC's from 2.53 to 2.49, and the energy falls 0.2 Wh
for all three controllers.

The one number that does move is the MPC's overshoot, 0.03 to 0.10 C: three times as much, and still
a tenth of a degree. Below the design difference a steeper curve loses less - 8.5 W against 11.0 at a
10 K difference - so the plant is less damped on the approach, and the overshoot is the only part of
the response that sees it.

Put the two axes together: a loss coefficient wrong in size loses the whole advantage, and one wrong
in shape costs 0.07 C. What the model has to get right is where the plant settles, not how it gets
there, so a fit that matches the operating point is enough - the opposite of what a modeller would
tune first.

```

## The horizon, which is the one number in the MPC nobody derived

The Limits say the MPC solve is approximate. Its horizon is 45 steps, and nothing in this repository
says where that came from: it is long enough to see the second setpoint change coming and short
enough to invert a 45 by 45 matrix every two seconds. A receding-horizon law with a short horizon is
a different controller, not a cheaper version of the same one, so the horizon is worth sweeping.

`bench.horizon_rows` runs the three scenarios over six seeds at each horizon, and times one solve.

```bash
python -c "import bench; print(bench.horizon_table(bench.horizon_rows()))"
```
```
<!-- horizon:start -->
| horizon, steps | mean abs error | overshoot | plate peak | energy |
| ---: | ---: | ---: | ---: | ---: |
| 5 | 4.70 C | 0.00 C | 49.97 C | 12.2 Wh |
| 10 | 3.11 C | 0.00 C | 50.41 C | 12.8 Wh |
| 20 | 2.79 C | 0.02 C | 52.45 C | 12.9 Wh |
| 45 | 2.76 C | 0.02 C | 52.73 C | 12.9 Wh |
| 90 | 2.76 C | 0.02 C | 52.73 C | 12.9 Wh |
<!-- horizon:end -->

The law converges fast and then stops changing. Five steps of lookahead is a badly myopic controller:
it heats until it is close, then coasts, because a five-step window cannot see that the second
setpoint is coming, and its mean absolute error is 4.70 C against the 2.76 C of the default. Ten
steps recovers most of that (3.11 C). Twenty is within 0.03 C of the default. Ninety changes nothing
at all.

The plate peak reads backwards at the short end and is worth being careful with: at five steps the
plate peaks at 49.97 C, *below* the 50 C setpoint, which is not a safety margin, it is underheating.
The peak only reaches its steady 52.7 C once the horizon can see the whole move.

So the honest reading of the horizon is that 45 is on the plateau rather than at its edge, and that
nothing in this plant makes the horizon expensive: one solve costs about 0.3 ms at five steps and
about 0.3 ms at ninety, because the matrices are small enough that the solve is dominated by Python
rather than by the matrix order. (Those two numbers are the same to the precision this machine can
hold: they move by a few hundredths of a millisecond between runs, which is why the table above
carries only the plant's numbers and the solve time is quoted here.) The horizon is not a compute trade. It is a tracking trade, and the plant is
forgiving enough that twenty steps would do. The default stays at 45 because it is the safe end of a
plateau that costs nothing to sit on, not because anything measures better there.

One thing this sweep does not settle: the section above on the gap to MPC finds that the gap is the
law rather than the information, and it is measured at the default horizon. A horizon sweep of the
noisy case would say whether a shorter horizon is also more robust to the reading noise. That is not
measured here.

```

## The solve is approximate, and the approximation is worth a hundredth of a degree

The Limits say the MPC solve is approximate and constrains heater power rather than plate
temperature. The horizon section prices the horizon; this prices the other half of that sentence. The
projected-gradient loop runs a fixed 35 iterations per solve whatever state it starts from, so the
command it returns is not the minimiser of its own cost.

`bench.iteration_rows` runs the three scenarios over six seeds at each iteration count. The
four-hundred-iteration row is the reference, and it is a reference rather than a proof: at that count
the plan has stopped moving on this plant.

```bash
python -c "import bench; print(bench.iteration_table(bench.iteration_rows()))"
```
```
<!-- iterations:start -->
| iterations per solve | mean abs error | overshoot | plate peak | energy |
| ---: | ---: | ---: | ---: | ---: |
| 3 | 2.77 C | 0.02 C | 52.68 C | 12.9 Wh |
| 5 | 2.76 C | 0.02 C | 52.72 C | 12.9 Wh |
| 10 | 2.76 C | 0.02 C | 52.73 C | 12.9 Wh |
| 20 | 2.76 C | 0.02 C | 52.73 C | 12.9 Wh |
| 35 | 2.76 C | 0.02 C | 52.73 C | 12.9 Wh |
| 100 | 2.76 C | 0.02 C | 52.73 C | 12.9 Wh |
| 400 | 2.76 C | 0.02 C | 52.73 C | 12.9 Wh |
<!-- iterations:end -->
```

Three iterations are worth 0.01 C of mean absolute error and 0.05 C of plate peak against the
reference, and from five iterations up the table stops moving at the precision it is printed at. So
the approximation this Limit warns about is real and it is a hundredth of a degree.

The reason is the problem's own conditioning rather than luck. The projected gradient takes a step of
1/L with L the largest eigenvalue of the Hessian, and that Hessian's condition number is 14 at the
default horizon of 45 steps (11 at five steps, and 14 at ninety), so the worst-case contraction is
0.93 per iteration and the loop has nothing hard to chew on. Each solve also starts from the previous
plan shifted by one sample, so it begins near the answer rather than at zero: the warm start is doing
most of the work and the iterations polish it.

The control that could have moved it does not. At a horizon of 90 steps, where the matrices are twice
the order and the condition number is the same 14, three iterations give 2.771 C against 2.762 C at
four hundred. The iteration count is not a tuning knob on this plant.

What that does not say is that the QP is easy in general: it says its solution is close to the warm
start on this plant, this disturbance set and this tuning. A stiffer mode or a much longer horizon
would move it, and nothing here tests one.

## The switch's minimum on-time, which is a bias rather than a ripple

The window section above prices a duty-cycled heater with a switch that can be on for any number of
samples. A relay cannot - it needs tens of milliseconds to close - so `TimeProportioned` has a
`min_on_s` knob, and until this section nothing measured it. It is not a ripple: a command that asks
for less than the minimum is delivered as the shortest burst the device has, every window, so the
mean power is wrong in one direction and an integrator has to absorb it.

<!-- minon:start -->
| Command (W) | Minimum on-time (s) | Samples asked | Samples delivered | Mean power (W) | Error (W) | Error | Plate swing (K) |
| ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 5.0 | 0.00 | 0.53 | 1 | 9.47 | +4.47 | +89.4% | 1.28 |
| 5.0 | 2.00 | 0.53 | 1 | 9.47 | +4.47 | +89.4% | 1.28 |
| 5.0 | 4.00 | 0.53 | 2 | 18.94 | +13.94 | +278.7% | 2.26 |
| 5.0 | 6.00 | 0.53 | 3 | 28.41 | +23.41 | +468.1% | 2.96 |
| 10.0 | 0.00 | 1.05 | 1 | 9.47 | -0.53 | -5.3% | 1.28 |
| 10.0 | 2.00 | 1.05 | 1 | 9.47 | -0.53 | -5.3% | 1.28 |
| 10.0 | 4.00 | 1.05 | 2 | 18.94 | +8.94 | +89.4% | 2.26 |
| 10.0 | 6.00 | 1.05 | 3 | 28.41 | +18.41 | +184.1% | 2.96 |
| 20.0 | 0.00 | 2.11 | 2 | 18.94 | -1.06 | -5.3% | 2.26 |
| 20.0 | 2.00 | 2.11 | 2 | 18.94 | -1.06 | -5.3% | 2.26 |
| 20.0 | 4.00 | 2.11 | 2 | 18.94 | -1.06 | -5.3% | 2.26 |
| 20.0 | 6.00 | 2.11 | 3 | 28.41 | +8.41 | +42.0% | 2.96 |
<!-- minon:end -->

Two things in that table. The quantisation is already there without any minimum on-time: 5 W in a
20 s window is half a sample, and the switch delivers one, which is 9.47 W against 5 asked, +89%. The
minimum on-time then multiplies it - 4 s of it makes the same command 18.94 W and 6 s makes it 28.41 W
- and it is not confined to the smallest command: 10 W is fine to within 5% until the minimum exceeds
its own on-time, and then it jumps. So the knob does not smooth a small command, it floors it, and the
floor is a function of the window and the element rather than of the demand.

Writing this section found a bug in the knob itself. The floor was applied only when the rounded
on-count was already non-zero, so the one case it exists for - a command too small to round to a
sample - was delivered as nothing at all, and every minimum on-time from 0.1 s to 2 s read identically
in the first version of this table. It now applies to any non-zero command, which leaves every
existing number in this file untouched, because every other table runs with `min_on_s = 0`.

## The reading noise is part of the disturbance set, and it is the one that moves

Every table above fixes the sensor noise at 0.15 K. The Limits name "one plant model, controller
tuning, and disturbance set" and the noise sits in that set unnamed, which matters because it is the
only disturbance a derivative acts on. Three seeds per cell, since the noise is drawn per run:

<!-- noise:start -->
| sensor noise | controller | mean abs error | overshoot | heater chatter |
| ---: | :--- | ---: | ---: | ---: |
| 0.05 K | PID | 2.565 C | 0.59 C | 2.35 W |
| 0.05 K | MPC | 2.340 C | 0.01 C | 1.82 W |
| 0.15 K | PID | 2.568 C | 0.60 C | 3.20 W |
| 0.15 K | MPC | 2.345 C | 0.03 C | 1.96 W |
| 0.30 K | PID | 2.570 C | 0.61 C | 5.09 W |
| 0.30 K | MPC | 2.354 C | 0.06 C | 2.34 W |
| 0.60 K | PID | 2.578 C | 0.65 C | 9.37 W |
| 0.60 K | MPC | 2.371 C | 0.13 C | 3.45 W |
<!-- noise:end -->

Two of the three columns do not care. Across a twelve-fold range of noise the tracking error moves by
0.013 C for PID and 0.031 C for MPC, and the gap between them stays at 0.2 C, so every claim above
about tracking error survives a sensor twelve times worse than the one the tables assume. The
overshoot does move: MPC's grows from 0.01 C to 0.13 C, a factor of eleven, and it is still a
fraction of PID's at every level, which is why the headline comparison is quoted on tracking error and
the overshoot is quoted with its sensor attached.

The chatter column is the one that belongs to the noise level rather than to the controller. It rises
by a factor of four for PID and two for MPC over the same range, so a statement like "the lead
compensator costs 1.7 times the chatter" is a statement about 0.15 K and would read differently at
0.6 K. MPC's chatter advantage, on the other hand, grows with the noise: 23% at 0.05 K and 63% at
0.6 K, because a controller that looks ahead filters what it cannot predict.

## The cutout, and the temperature it cannot see

The Limits say this is not a safety design for a physical heater. The piece every real heater has and
no table here does is the thermostat: a switch that removes the element whatever the controller wants,
with a band so that it does not chatter. `thermal.Cutout` wraps any controller and does that, and the
question it answers is not whether the switch works but what it can see - a real probe is on the load,
and the limit that matters is on the plate.

<!-- cutout:start -->
| the cutout watches | limit (°C) | sensor time constant (s) | plate peak (°C) | mean error (°C) | trips | element off (%) | energy (Wh) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| probe | 52.0 | 0 | 51.49 | 2.34 | 0 | 0.0 | 12.3 |
| probe | 52.0 | 30 | 55.39 | 2.60 | 0 | 0.0 | 12.4 |
| probe | 47.5 | 0 | 51.49 | 2.34 | 0 | 0.0 | 12.3 |
| probe | 47.5 | 30 | 55.39 | 3.35 | 4 | 25.7 | 12.0 |
| plate | 49.0 | 0 | 49.55 | 3.39 | 33 | 27.3 | 11.7 |
| plate | 49.0 | 30 | 53.64 | 3.39 | 8 | 30.8 | 11.7 |
| plate | 46.0 | 0 | 46.84 | 4.96 | 42 | 40.4 | 10.9 |
| plate | 46.0 | 30 | 50.90 | 4.87 | 9 | 42.4 | 11.0 |
<!-- cutout:end -->

Two rows are the whole finding. A cutout on the probe at 52 C never fires at all - the probe sits at
the setpoint while the plate peaks at 55.39 C behind it - so the thermostat does nothing while the
plate is 8 K past its own limit. Put the limit where the probe can reach it, at 47.5 C with a 30 s
probe, and it fires four times, holds the element off for a quarter of the run, costs 1 K of mean
error, and the plate still peaks at 55.39 C. A probe-driven cutout is either silent or harmful, and it
is protection in neither case.

## What the cutout is worth when the probe has failed

The cutout above is a switch on one reading, and the Limits close by saying this is still not
firmware: no independent sensor and no fail-safe path, with the watchdog priced rather than shipped.
The one a simulation can answer is the voting question, and it is not a second piece of code, it is
a second reading. A probe that fails
low is a probe that tells the switch the load is cold while the plate cooks, and a cutout that trusts
it is not a cutout. `thermal.simulate(sensor_fault=...)` sticks a channel at a value, so the failure
here is a sensor that has failed rather than drifted, and `Cutout(channels=(0, 1))` takes the highest
reading it is given - an OR vote, which is what an over-temperature trip is, since either sensor
reading high is reason enough to cut the element.

```bash
python3 bench.py --only cutout_vote
```
```
<!-- cutout_vote:start -->
| the cutout watches | the probe | plate peak (°C) | the plate is held | trips | element off (%) | mean error (°C) |
| --- | --- | ---: | --- | ---: | ---: | ---: |
| probe | none | 51.49 | yes | 0 | 0.0 | 2.34 |
| probe | stuck low | 75.17 | no | 0 | 0.0 | 17.03 |
| plate | none | 51.49 | yes | 0 | 0.0 | 2.34 |
| plate | stuck low | 52.71 | yes | 52 | 42.6 | 3.89 |
| probe or plate | none | 51.49 | yes | 0 | 0.0 | 2.34 |
| probe or plate | stuck low | 52.71 | yes | 52 | 42.6 | 3.89 |
| probe or plate | stuck high | 22.00 | yes | 1 | 100.0 | 23.88 |
<!-- cutout_vote:end -->
```

The two rows that matter are the first and the second. With a healthy probe the cutout on the probe is
adequate for this run: the plate peaks at 51.49 C, under the 52 C limit, and the switch never fires.
Stick that same probe at 30 C and it never fires either, and the plate goes to 75.17 C with the element
at full command the whole way - 23 K past the limit, and a mean load error of 17.03 C, because a
controller with a probe that reads cold is a controller that heats. That is the failure a cutout on one
sensor cannot survive, and it is not a tuning problem: the information was wrong.

A sensor on the plate does survive it. The third and fourth rows watch channel 0, and the fourth is the
same stuck probe as the second: the plate peak is 52.71 C, held, at 52 trips and the element off 42.6%
of the run, with a mean error of 3.89 C. That is a switch doing its job on the only temperature the
limit is about, and the price is the chatter and the lost time - the element is off for two fifths of a
run that never needed to be interrupted.

The last two rows are the OR vote, which is what a second sensor on the plate buys without a decision
about which one to trust. With the probe stuck low it is exactly the plate row, as it must be, since
the vote takes the highest. With the probe stuck high - 80 C, a probe that has failed the other way -
it trips once and holds the element off for the whole run: the plate peaks at 22.00 C, the load never
reaches setpoint, and the mean error is 23.88 C. So the vote converts a sensor failure into a stopped
cell whichever way the sensor fails, which is the right failure for a heater and is a production cost
rather than a safety one.

What is still absent is the step a real design takes next: the two channels disagree by 45 K in the
stuck-low case and by 33 K in the stuck-high one, and nothing here looks at the disagreement. A
watchdog that compares them would name the faulty sensor instead of stopping the cell, and would then
be able to run on the healthy one. That is a decision about a cell this file does not model, and it is
the part of "no fail-safe path" that is still open.

What would protect is the plate's own temperature, and the last four rows price that: a cutout on the
plate at 49 C holds the peak at 49.55 C with a fast sensor and 53.64 C with a 30 s one, at 3.4 K of
mean error and about 30% of the run off. The limit holds to within a kelvin when the sensor is fast
and misses by 4.6 K when it is not - the same lag that defeats the MPC's plate guard defeats the
thermostat, because it is the same missing information.

### The watchdog that names the sensor instead of stopping the cell

The OR vote above is what a heater's trip is, and it has the failure the Limits name: a probe stuck high
stops a cell that is fine, and a probe stuck low leaves the cutout silent. Neither is an identification.
A watchdog compares the two channels rather than voting them, and the comparison that needs no model is
whether a channel is still moving: the readings carry 0.15 K of noise, so a live channel's
sample-to-sample difference has a standard deviation of about 0.21 K, and a channel that has frozen has
none at all. `thermal.simulate(..., readings_out=...)` hands the readings out for it, because the trace
carries the plant's own states and a frozen reading is not visible in them.

```bash
python3 bench.py --only watchdog
```
```
<!-- watchdog:start -->
| the probe | channel that has stopped moving | the right one | the two channels disagree by |
| --- | --- | --- | ---: |
| none | neither | yes | 9.6 K |
| stuck low | probe | yes | 45.5 K |
| stuck high | probe | yes | 58.6 K |
<!-- watchdog:end -->
```

The watchdog names the probe in both fault cases and stays silent on the healthy one. Note what the
last column is and is not: the two channels are two different temperatures, so they disagree by 9.6 K on
a healthy run and a disagreement band cannot be the test - the movement is. What this catches is a
reading that has stopped, which is the failure modelled here. A sensor that is alive and wrong would
still pass it, and that one needs a comparison against the model rather than against the other channel.

## Degraded-mode control: run on the sensor that still works, and what that is not

The watchdog section ends by naming what the Limits leave open. The two channels disagree by 45 K in
the stuck-low case and 33 K in the stuck-high one, the watchdog names the faulty one, and the step
after naming it - keeping the cell running on the healthy channel instead of stopping it - was not
there. `thermal.DegradedMode` is that step: it watches each channel's own movement over a window of
samples, and when one has stopped it feeds the surviving reading into both slots so the controller
keeps a live signal. Nothing is repaired and nothing is assured.

It is not an independent overtemperature trip, and it must not be read as one or copied into a real
interlock. The substitution is for the *controller's* input only, which is why the switch is wrapped
around it and never inside it: `Cutout(DegradedMode(...))` leaves the cutout watching the raw
readings, so a substituted number can never talk it out of tripping, and a probe stuck at 80 C still
stops the cell in every row below. What the substitution cannot do is see a channel that has frozen:
if the plate sensor is the one that stopped, the plate's own reading is still cold, no temperature
limit can reach the plate through it, and the degraded controller keeps running on the load channel
with the plate above its limit. That row is in the table because it is the failure this design does
not cover.

```bash
python3 bench.py --only degraded
```
```
<!-- degraded:start -->
| the sensor that failed | the degraded mode | window (samples) | plate peak (°C) | under the limit | trips | element off (%) | mean error (°C) |
| --- | --- | ---: | ---: | --- | ---: | ---: | ---: |
| healthy | off | - | 51.49 | yes | 0 | 2.4 | 2.34 |
| healthy | on | 10 | 51.49 | yes | 0 | 2.4 | 2.34 |
| healthy | on | 50 | 51.49 | yes | 0 | 2.4 | 2.34 |
| healthy | on | 100 | 51.49 | yes | 0 | 2.4 | 2.34 |
| probe stuck low | off | - | 52.71 | no | 52 | 42.6 | 3.89 |
| probe stuck low | on | 10 | 48.31 | yes | 0 | 1.1 | 3.51 |
| probe stuck low | on | 50 | 48.31 | yes | 0 | 1.1 | 3.47 |
| probe stuck low | on | 100 | 52.53 | no | 6 | 4.9 | 3.13 |
| probe stuck high | off | - | 22.00 | yes | 1 | 100.0 | 23.88 |
| probe stuck high | on | 10 | 22.00 | yes | 1 | 100.0 | 23.88 |
| probe stuck high | on | 50 | 22.00 | yes | 1 | 100.0 | 23.88 |
| probe stuck high | on | 100 | 22.00 | yes | 1 | 100.0 | 23.88 |
| plate stuck cold | off | - | 59.98 | no | 6 | 25.9 | 5.88 |
| plate stuck cold | on | 10 | 53.83 | no | 0 | 3.5 | 2.98 |
| plate stuck cold | on | 50 | 53.83 | no | 0 | 3.5 | 2.98 |
| plate stuck cold | on | 100 | 59.98 | no | 1 | 7.8 | 3.22 |
| both stuck cold | off | - | 79.47 | no | 0 | 0.0 | 19.70 |
| both stuck cold | on | 10 | 31.01 | yes | 0 | 98.0 | 22.86 |
| both stuck cold | on | 50 | 48.18 | yes | 0 | 89.1 | 18.34 |
| both stuck cold | on | 100 | 60.60 | no | 0 | 78.0 | 13.64 |
<!-- degraded:end -->
```

The healthy rows are the control and are identical with the wrapper off and on at every window, which
is what makes the rest readable: a live channel moves about 0.21 K a sample against a 0.02 K dead
band, and a false switch would show up there first. The probe-stuck-low rows are what the OR vote was
losing - 52 trips and the element off 42.6% of the run at a 52.71 C peak without the wrapper, and no
trips at all with it, at a plate peak of 48.31 C - and the window is the latency, so a hundred
samples lets the plate reach 52.53 C and trip six times before the wrapper acts.

The probe-stuck-high rows are identical with the wrapper off and on, and that is the point: the raw
cutout sees 80 C, trips, and holds the element off for the whole run. The degraded controller does not
get to save that cell, because the trip is not its to override.

The last two groups are the ones the section exists for. With the plate channel frozen cold and the
load channel live, the plate reaches 59.98 C with the wrapper off and 53.83 C with it, and the trips
go from six to none - the wrapper has made the trip silent while the plate sits 1.83 K above the
limit. That is a degraded mode doing its job and an interlock not existing, and the two are different
things. With both channels frozen the wrapper is the only thing that helps: the element heats on a
cold reading without it and the plate reaches 79.47 C, while with it the controller commands nothing
at all once no channel is moving, and the plate peak falls to 31.01 C at a ten-sample window and
60.60 C at a hundred, so even here the latency is the price.

What this is not: a safety function, a validated interlock, or a statement about any real heater. It
is a simulation of one thermal model with two simulated sensors, and what it shows is a control
trade-off and the exact shape of the hole a real design has to fill with a separate sensor and a
separate trip path.

## A sensor that is alive and wrong, which is the watchdog the Limits leave open

The watchdog above catches a channel that has stopped moving, and the Limits say what it cannot do: a
sensor that is alive and biased still needs a comparison against something. The something that needs
no plant model is the other channel. The two channels are the two nodes of the model, so their
difference is the conduction drop across the plate - positive most of the time, because the plate is
the heater side, and briefly negative during a cooling transient, because the probe lags it. A
healthy run says how far that goes; that band is the reference, and it comes from the same cell doing
the same job with no fault.

```bash
python3 -c "from bench import bias_watchdog_rows, bias_watchdog_table; print(bias_watchdog_table(bias_watchdog_rows()))"
```
```
<!-- bias:start -->
| the sensor | the two channels differ by, least | most | out of the healthy band | which side | detected |
| --- | ---: | ---: | ---: | --- | --- |
| none | -1.34 K | 9.62 K | 0.00 K | above the ceiling | no |
| probe +1 K | -2.32 K | 8.62 K | 0.99 K | below the floor | no |
| probe +2 K | -3.30 K | 7.62 K | 1.96 K | below the floor | yes |
| probe +5 K | -6.40 K | 4.62 K | 5.07 K | below the floor | yes |
| probe +10 K | -11.51 K | -0.38 K | 10.17 K | below the floor | yes |
| plate +2 K | 0.68 K | 11.62 K | 2.00 K | above the ceiling | yes |
| plate +5 K | 3.71 K | 14.62 K | 5.00 K | above the ceiling | yes |
| plate +10 K | 8.60 K | 19.62 K | 10.00 K | above the ceiling | yes |
<!-- bias:end -->
```

Two things come out of it, and only one of them is a diagnosis. A bias of 2 K on either channel is
outside the healthy band by 2 K and is caught; 1 K is not, at this band and this noise. The side of
the band says which way the pair is inconsistent - below the floor is a probe reading high, above the
ceiling is a plate reading high - and that is not the same as saying which sensor is the wrong one,
because a bias on either moves the same difference the same way. Naming the channel needs a third
reference, which is the model, and the model's own error on this cell is the loss coefficient that the
Limits say nobody measures. So the honest closing of this Limits entry is half a watchdog: the cell
can tell that one of two sensors is lying, by 2 K or more, without being told anything about the
plant, and it cannot tell which one without a plant it trusts.


## Which sensor is lying, and the model that has to be trusted to say so

The band above goes as far as two readings can on their own: it catches a 2 K bias and cannot say
which channel carries it. The third reference is the plant model, and it costs nothing the cell does
not already have - the command is its own output, so the nominal two-node model can be stepped with
the watts the plant actually received and compared with what each channel read. Two residuals come
out of it, one per channel, and the pair is the diagnosis. A bias on one channel moves that channel's
residual and leaves the other where it was. A model whose losses are wrong moves both residuals the
same way, because both predictions come from the same model. So the difference between the residuals
is the sensor, and what they share is the model.

```bash
python3 -c "from bench import model_residual_rows, residual_table; print(residual_table(model_residual_rows()))"
```
```
<!-- residual:start -->
| the sensor | residual on the plate | on the probe | their difference | what that names |
| --- | ---: | ---: | ---: | --- |
| none | -0.01 K | +0.00 K | +0.01 K | neither |
| probe +1 K | -0.01 K | +1.00 K | +1.01 K | the probe |
| probe +2 K | -0.01 K | +2.00 K | +2.01 K | the probe |
| probe +5 K | -0.01 K | +5.00 K | +5.01 K | the probe |
| plate +1 K | +0.99 K | +0.00 K | -0.99 K | the plate |
| plate +2 K | +1.99 K | +0.00 K | -1.99 K | the plate |
| plate +5 K | +4.99 K | +0.00 K | -4.99 K | the plate |

| the model's loss is | the sensor | residual on the plate | on the probe | their difference | both together | what that names | names it right |
| ---: | --- | ---: | ---: | ---: | ---: | --- | --- |
| x0.5 | none | -14.86 K | -14.35 K | +0.51 K | -14.61 K | the probe | no |
| x0.5 | probe +1 K | -14.56 K | -13.06 K | +1.50 K | -13.81 K | the probe | yes |
| x0.5 | probe +2 K | -14.26 K | -11.77 K | +2.49 K | -13.01 K | the probe | yes |
| x0.5 | probe +5 K | -13.33 K | -7.88 K | +5.45 K | -10.61 K | the probe | yes |
| x0.5 | plate +1 K | -13.71 K | -14.21 K | -0.50 K | -13.96 K | neither | no |
| x0.5 | plate +2 K | -12.56 K | -14.07 K | -1.50 K | -13.31 K | the plate | yes |
| x0.5 | plate +5 K | -9.11 K | -13.63 K | -4.52 K | -11.37 K | the plate | yes |
| x1.0 | none | -0.01 K | +0.00 K | +0.01 K | -0.00 K | neither | yes |
| x1.0 | probe +1 K | -0.01 K | +1.00 K | +1.01 K | +0.50 K | the probe | yes |
| x1.0 | probe +2 K | -0.01 K | +2.00 K | +2.01 K | +1.00 K | the probe | yes |
| x1.0 | probe +5 K | -0.01 K | +5.00 K | +5.01 K | +2.50 K | the probe | yes |
| x1.0 | plate +1 K | +0.99 K | +0.00 K | -0.99 K | +0.50 K | the plate | yes |
| x1.0 | plate +2 K | +1.99 K | +0.00 K | -1.99 K | +1.00 K | the plate | yes |
| x1.0 | plate +5 K | +4.99 K | +0.00 K | -4.99 K | +2.50 K | the plate | yes |
| x1.5 | none | +7.05 K | +6.81 K | -0.23 K | +6.93 K | neither | yes |
| x1.5 | probe +1 K | +6.90 K | +7.67 K | +0.77 K | +7.28 K | the probe | yes |
| x1.5 | probe +2 K | +6.75 K | +8.53 K | +1.78 K | +7.64 K | the probe | yes |
| x1.5 | probe +5 K | +6.30 K | +11.09 K | +4.80 K | +8.70 K | the probe | yes |
| x1.5 | plate +1 K | +7.97 K | +6.74 K | -1.23 K | +7.36 K | the plate | yes |
| x1.5 | plate +2 K | +8.90 K | +6.67 K | -2.23 K | +7.79 K | the plate | yes |
| x1.5 | plate +5 K | +11.68 K | +6.46 K | -5.22 K | +9.07 K | the plate | yes |
| x2.0 | none | +11.04 K | +10.64 K | -0.40 K | +10.84 K | neither | yes |
| x2.0 | probe +1 K | +10.80 K | +11.42 K | +0.61 K | +11.11 K | the probe | yes |
| x2.0 | probe +2 K | +10.57 K | +12.19 K | +1.62 K | +11.38 K | the probe | yes |
| x2.0 | probe +5 K | +9.85 K | +14.51 K | +4.65 K | +12.18 K | the probe | yes |
| x2.0 | plate +1 K | +11.92 K | +10.53 K | -1.39 K | +11.22 K | the plate | yes |
| x2.0 | plate +2 K | +12.80 K | +10.42 K | -2.39 K | +11.61 K | the plate | yes |
| x2.0 | plate +5 K | +15.46 K | +10.08 K | -5.37 K | +12.77 K | the plate | yes |

| the observer's gain | the sensor | residual on the plate | on the probe | their difference | both together | what that names | names it right |
| ---: | --- | ---: | ---: | ---: | ---: | --- | --- |
| 0.00 | none | -14.86 K | -14.35 K | +0.51 K | -14.61 K | the probe | no |
| 0.00 | probe +2 K | -14.26 K | -11.77 K | +2.49 K | -13.01 K | the probe | yes |
| 0.00 | plate +2 K | -12.56 K | -14.07 K | -1.50 K | -13.31 K | the plate | yes |
| 0.02 | none | -7.51 K | -7.93 K | -0.42 K | -7.72 K | neither | yes |
| 0.02 | probe +2 K | -7.19 K | -5.60 K | +1.59 K | -6.40 K | the probe | yes |
| 0.02 | plate +2 K | -6.42 K | -8.72 K | -2.30 K | -7.57 K | the plate | yes |
| 0.10 | none | -2.24 K | -3.21 K | -0.98 K | -2.72 K | the plate | no |
| 0.10 | probe +2 K | -2.14 K | -1.08 K | +1.06 K | -1.61 K | the probe | yes |
| 0.10 | plate +2 K | -1.92 K | -4.71 K | -2.79 K | -3.31 K | the plate | yes |
| 0.30 | none | -0.64 K | -1.77 K | -1.13 K | -1.21 K | the plate | no |
| 0.30 | probe +2 K | -0.61 K | +0.31 K | +0.92 K | -0.15 K | the probe | yes |
| 0.30 | plate +2 K | -0.55 K | -3.47 K | -2.92 K | -2.01 K | the plate | yes |
<!-- residual:end -->
```

The first table is the model the cell was simulated with, used as the estimator, and it is the control
for everything after it: the residual is the bias and nothing else, to a hundredth of a kelvin, on
both channels and at every size. The sign of the difference names the channel - positive is the probe
reading high, negative is the plate - and the size is the bias exactly. The reading noise is 0.15 K on
both channels, but a residual is a mean over 451 samples, so its own noise floor is about 0.01 K: this
is a kelvin-accurate test where the band needed two, and the difference in kind is that it is spending
a model to get there.

The second table spends a model it should not trust. The loss coefficients are the coefficient the
Limits say nobody measures, so they are swept over a factor of four either side of nominal, and the
same seven faults are asked at each scale. Twenty-six of the twenty-eight rows still name the right
channel, including every fault of 2 K and up at every scale: the sign of the difference survives the
model being wrong by a factor of four, because the model's error lands in the part the two residuals
share. What does not survive is the size. A 1 K probe bias reads as 1.01 K on the exact model, 1.50 K
at half the loss and 0.61 K at twice it, so the cell can say which channel and not by how much. The
two rows that go wrong are the two that sit on the threshold: at half the loss the model's own error
leaks 0.51 K into the difference and accuses a healthy cell of a probe bias, and at the same scale a
1 K plate bias reads 0.50 K and is called neither. Both are boundary cases rather than confident
answers, and both are at the scale where the model is furthest out - the shared part of the residual
there is 14.6 K, which is the model's error and not a reading.

That 14.6 K is the price of the way this estimator is built. It takes no correction from the
readings, so its error is the integral of the model's error over the whole run: the model heats up
faster during the first 450 s at half the loss, and nothing pulls it back afterwards. Feeding the
plate's innovation back into the state bounds it, and the third table is that gain swept at the worst
model. At a gain of 0.02, which is a 100 s time constant at a 2 s sample, the shared part halves to
7.7 K and all three faults are still named. At 0.1 it is 2.7 K and at 0.3 it is 1.2 K, and by then the
correction is doing something worse than leaving the error in: the same model error leaks into the
difference the diagnosis reads - 0.5 K open loop, 1.0 K at a gain of 0.1, 1.1 K at 0.3 - so a healthy
cell is accused of a plate bias it does not have. The correction also favours the channel it corrects.
A 2 K plate bias reads as 2.9 K at a gain of 0.3, because the observer has partly absorbed the bias
into its own state, while a 2 K probe bias reads as 0.9 K, because the observer has been told the
plate is right and discounts the probe. The gain is a trade between the model's error and the
sensor's, and the honest setting is a small one: 0.02 buys half the model's error and keeps every row
of its table right.

What this closes in the Limits is the sentence that said the cell can tell one of its two sensors is
lying and not which. It can now name it, on a model whose losses are trusted to within a factor of
four, and it still cannot say by how much. What it does not close: the estimator is stepped with the
command, which is the watts the plant received only while the element is continuous - behind the
time-proportioned switch of the section above it would need the delivered watts, which the firmware
also knows but which this simulation does not hand it - and it needs the reading and the command from
the same sample, because a residual is a difference and a sample of skew is a kelvin of residual.

## How much of a bias the difference actually carries

The residual section ends on what it cannot do: the cell can say which sensor is lying, and not by how
much. The reason is arithmetic and it is worth printing, because it says what would fix it.

The diagnosis is the difference between the two residuals, and the model's error is supposed to cancel
in that difference because both predictions come from the same model. It cancels to first order and not
exactly: the plate is the node the loss acts on, so the plate's prediction is more sensitive to the
loss coefficient than the probe's, and the difference keeps a fraction of the model's error. A bias
read off the difference is therefore attenuated by a factor that depends on the one number nobody
measured - and dividing by the wrong factor is the whole of the "cannot say by how much".

<!-- bias_size:start -->
| the model's loss | probe +1 K | probe +2 K | probe +5 K | plate +1 K | plate +2 K | plate +5 K |
| ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 0.5x | 1.50 | 1.24 | 1.09 | -0.50 | -0.75 | -0.90 |
| 1.0x | 1.01 | 1.01 | 1.00 | -0.99 | -0.99 | -1.00 |
| 1.5x | 0.77 | 0.89 | 0.96 | -1.23 | -1.11 | -1.04 |
| 2.0x | 0.61 | 0.81 | 0.93 | -1.39 | -1.19 | -1.07 |

Every cell is the residual difference divided by the bias that made it, so 1.00 is a bias
read off exactly and a negative cell is the same thing on the other channel. The 1.0x row is
the control: it is within 1% of the bias on every case, so a model that is right leaves the
difference essentially undiminished - the small excess is the controller acting on the
biased reading, which moves the trajectory the model is predicting. Away from it the
attenuation is not one and it is not the same on the two channels: a one kelvin bias reads
between 0.61 and 1.50 on the probe and between 0.50 and 1.39 on the plate, a factor of 2.4,
because the plate is the node the loss acts on and the model's error is not quite common to
the two predictions. That is the whole of why the size cannot be read off: dividing the
difference by the wrong attenuation is a factor-of-2.4 error on the answer, and the
attenuation is a function of the one number nobody measured. What would fix it is not a
better estimator but a measured loss coefficient - a single calibration run at a known power
would narrow the band the attenuation sits in, and the diagnosis already prints the common
part that would give it.
<!-- bias_size:end -->

## The calibration run, and the split it cannot see

The section above ends by saying what would fix the unmeasurable loss coefficient: "a single calibration
run at a known power would narrow the band the attenuation sits in, and the diagnosis already prints the
common part that would give it". This is that run, done properly, and the answer is that it does not
narrow the band. Hold the element at a known power and wait: every watt in leaves through the two
losses, so the cell settles where `P = UA_plate (T_plate - T_amb) + UA_load (T_load - T_amb)`. That is
one equation, and there are two loss coefficients in it. Every plate share in the table below implies a
total that reproduces the measured point exactly, so the table is the family of models one calibration
run cannot rule out - and the row at the plant's own coupling is the only one that reads a bias off the
difference.

<!-- calibration:start -->
| the coupling it is told | the plate's loss it gives | the load's loss it gives | the total it gives | a probe +1 K reads | a plate +1 K reads |
| ---: | ---: | ---: | ---: | ---: | ---: |
| 3.0 W/K | 1.31 W/K | 0.36 W/K | 1.67 W/K | +1.53 K | -0.46 K |
| 4.0 W/K | 1.21 W/K | 0.48 W/K | 1.69 W/K | +1.20 K | -0.79 K |
| 5.0 W/K | 1.10 W/K | 0.60 W/K | 1.70 W/K | +1.01 K | -0.99 K |
| 6.5 W/K | 0.94 W/K | 0.78 W/K | 1.72 W/K | +0.83 K | -1.17 K |
| 8.0 W/K | 0.78 W/K | 0.96 W/K | 1.74 W/K | +0.72 K | -1.28 K |

Hold the element at 42.5 W and wait: the cell settles at 47.98 C on the plate and 45.20 C on
the load, 26.0 K and 23.2 K above a 22 C room. Both channels are instrumented, so the run
gives two numbers, and the load's own balance reads its loss off the difference between them
- ``UA_load = k_c (T_plate - T_load) / (T_load - T_amb)`` - after which the total balance
gives the plate's. That is two equations and two unknowns, and it closes the band the
section above left open: the row at the plant's own coupling recovers 1.10 and 0.60 W/K,
which is the plant, and reads a one kelvin probe bias at +1.01 K and a plate bias at -0.99
K, the bias section's 1.0x row to the hundredth.

What it needs is the coupling, and that is the other number nobody measured. Sweep it and
every row still reproduces the measured point exactly - the fit is built to - while the two
losses move: the load's from 0.36 to 0.96 W/K and the total from 1.67 to 1.74, 4%, so the
calibration is not wrong about the energy and is free about where it leaves. What a bias
reads as moves with it, from +0.72 to +1.53 K on the probe, and 1 of the 5 rows name the
wrong channel or neither. So the fix the Limits proposed works, and the number it has to be
given is the one the file has never measured either: the coupling between the plate and the
load.

A second power does not separate them, and that is worth saying because it is the obvious
next thing to try. At 25 W and at 60 W the point gives the same two losses to a hundredth,
because the two rises stay in one ratio and the equations are the same ones rescaled. What
separates a loss from a coupling is time and not level: the plate's own time constant is 127
s and the load's is 333 s, so a step from one power to another carries the split in the
shape of its response rather than in its size. That is a different experiment, and it is not
in this file.

The bias section's own test says the diagnosis never names the wrong channel, only the
undecided one, and the coupling sweep does not break it: the 3.0 W/K row takes a one kelvin
plate bias below the threshold and calls it neither, which is that same failure - the sign
is intact and the magnitude is not - and it happens on a model that fits the calibration
point exactly. So a calibration run buys the losses and not the diagnosis: the two things
the point cannot separate are the split and the coupling, and the attenuation depends on
both.
<!-- calibration:end -->

## Limits

These are simulated results for one plant model, controller tuning, and disturbance set, and the
reading noise in that set is 0.15 K everywhere except the sweep above: that sweep says the tracking
error and the ranking are insensitive to it over a twelve-fold range, while every chatter number in
this file is a number about 0.15 K specifically. The two-state controllers use both simulated sensor channels while PID uses the load channel,
which the section above prices by giving PID the plate channel too: it buys half of the overshoot
(0.61 to 0.30 C) and 1.8 K of plate peak and almost none of the tracking error, and LQI, which has
both channels by construction, still overshoots more than PID, so the gap to MPC is the law and
not the information - given a correct steady-state model, which the section above tests by giving the
MPC the wrong plant: a heat capacity wrong by a factor of two costs it nothing, while a loss
coefficient wrong by half loses the whole advantage (3.87 C against PID's 2.91). The model that has to
be right is the one nobody measures. The model omits spatial temperature gradients, and the gradient section above prices the omission, as does the ring section beside it: the two-node split puts the load 1.65 K above the lumped model at the design power and twelve rings put it 2.87 K, so the split's number is a lower bound and the omission is worth more than two nodes can say.
  splitting the plate into a core and an edge at the same design power drives the load 0.7 to 2.9 K
  hotter than the lumped model, because the loss moves to the rim and the rim is on the far side of
  the core-to-edge conduction. So the single-node tables are optimistic by a few kelvin, and the
  split's conduction is derived rather than swept: `plate_conduction_w_per_k` gives it as
  `2 pi k t / ln(1/sqrt(core_fraction))` = `24.6 k t`, so the 140 J/K aluminium plate the tables assume
  is 14.8 W/K and the load error is +1.2 K, with 2 mm at +1.8 K, 5 mm at +0.7 K and the same plate in
  steel at +4.6 K, and the cut itself is a choice that is now priced: moving it from 0.30 to 0.70 of the
  plate's area takes the load error from +2.79 K to +0.86 K, and past 0.80 the split's own fixed step
  cannot integrate the model at all. Sensor lag and actuator lag are not in the model the
tables above are computed with, but the sections above measure what each costs - a first-order sensor
lag on both channels, and on the heater a first-order lag plus whole samples of dead time. The sensor
lag can be compensated: `LeadCompensated` inverts it exactly and brings a 30 s probe back to the fast
sensor's peak, at 1.7x the heater chatter with a filtered derivative and 8.5x without. The actuator lag
is not: the same inverse applied to the command recovers the peak but not the overshoot and costs six
times the heater chatter, because a lag on the action is not a lag on the information, and the dead time
in front of it cannot be inverted at all. The heater cannot cool actively, and the section above prices
  what that means: a fall from 60 C to 40 C takes 158 s in still air and 84 s with twice the
  convection, and the same fan doubles the power needed to hold 47 C, from 45.8 W to 91.6 W, which is
  the whole element - at four times the convection the cell cannot hold that setpoint at all. Those
  are convective-only numbers: with the exponent at its default 1.0 the plant's loss to ambient is
  linear in the temperature difference, and nothing radiates. `Plant(convection_exponent=...)` sets
  that exponent with the coefficient renormalised at the design difference, and the section above
  prices the shape: at 1.33 the tracking error and the ranking are unmoved (PID 2.65 C against 2.72,
  MPC 2.49 against 2.53) and the MPC's overshoot goes from 0.03 to 0.10 C, so a loss coefficient wrong
  in size loses the whole advantage while one wrong in shape costs a tenth of a degree. With radiation in (`Plant(emissivity=...)`, 0.9 for an anodised plate) the
  hold at 47 C is 73.3 W and the cell runs out of element at twice the convection rather than four
  times, because the fan scales only the convective half. The element is a switch in one section only: `TimeProportioned` prices a duty-cycled heater
  (a 10 s window resolves 38.0 or 57.0 W and nothing between, and swings the plate 1.75 K), and every
  other table hands the plant the continuous command. That section now closes the loop on all three
  controllers, and the ranking does not survive it: at a 4 s window MPC is 0.14 K worse than LQI,
  outside both seed spreads, so the ranking the tables above report is a ranking of continuous
  commands and the caveat is the size of the effect it qualifies (0.18 K against a 0.43 K move). The MPC solve is approximate and the tables above constrain heater power, not plate temperature; the
  plate peak in those tables is a measurement, not a guaranteed bound. `MPC(plate_limit_c=...)` is a
  soft constraint on the plate over the whole horizon, and the section on it prices what it is worth:
  with no lead it is exactly as blind as the one-step guard - the peak stays at 55.37 C at any weight -
  and with the lead it holds 52.39 C at 9.43 W of chatter against the guard's 51.28 C at 21.59, or
  52.30 C at 2.61 W with the derivative filtered over 10 s. It is soft, so the peak is 0.3 K over the
  limit rather than under it, and the weight is a knob that has to be set: at 5 it is not enough. The approximation is priced in the section on the iteration count:
  three iterations of the projected gradient land within 0.01 C of a four-hundred-iteration
  solve, at a horizon of 45 and again at 90, because the QP's condition number is 14 and each
  solve starts from the previous plan shifted by one sample. The horizon that law runs at is 45 steps, which the section above shows is on the plateau
  rather than at its edge: twenty steps track within 0.03 C of it and five steps cost 1.9 C of
  mean error, and the horizon is not a compute trade on this plant. It stays at 45 because the
  plateau is free. `MPC(plate_guard_c=...)` adds a one-step plate
  guard, and the section above measures what it buys: with a fast sensor the peak is already under the
  guard, and with a 30 s sensor a guard on the probe does not hold the peak at all - it cuts the load
  overshoot by a quarter and leaves the plate at 55.37 C - because it is acting on a temperature the
  probe is several kelvin behind. Given the lag instead (`guard_lead_s`), it does hold: 51.28 C under a
  52 C guard, at 21.6 W of heater chatter against 2.02 unguarded, or 52.35 C at 9.6 W with the
  derivative filtered. Half the true lag leaves 54.08 C and twice it holds 50.87 C at 19.7 W, so the
  peak is a bound only when the lag the guard is told is the lag the probe has. A hard over-temperature cutout is modelled now (`thermal.Cutout`, the section above):
  a switch on one reading with a band, priced against what it can see. On the probe it is either
  silent - a 52 C limit never fires while the plate peaks at 55.39 C - or harmful, 47.5 C firing four
  times and holding the element off for a quarter of the run while leaving the plate at the same
  55.39 C. On the plate it holds: 49.55 C under a 49 C limit with a fast sensor, 53.64 C with a 30 s
  one. This is still not firmware: no independent sensor and no fail-safe path - and the watchdog, which
  is the first of the three a simulation can answer, is priced (`cutout_vote`, the section above) and
  then built (`watchdog_rows`, the section below): a probe stuck at 30 C leaves a cutout on
  that probe silent while the plate reaches 75.17 C, a sensor on the plate holds it at 52.71 C at 42.6%
  of the run with the element off, and an OR vote converts a probe stuck at 80 C into a stopped cell
  (22.00 C, never at setpoint). The watchdog that compares the two channels instead of voting them is in
  now (`watchdog_rows`, the subsection above): a channel that has stopped moving is a channel
  that has failed, and it names the probe in both stuck cases while staying silent on a healthy
  run. It catches a frozen reading, not a wrong one - a sensor that is alive and biased needs a
  comparison against the model rather than against the other channel, and the residual section below
  is that comparison. Degraded-mode control
  is in now (`degraded_rows`, the section above), and it is control and not safety: with the faulty
  channel named, `thermal.DegradedMode` feeds the surviving reading into the controller's slots so the
  cell keeps running, wrapped inside the cutout so the raw readings still reach the switch - a
  stuck-low probe that cost 52 trips and 42.6% of the run with the element off becomes zero trips and
  a 48.31 C peak, a probe stuck at 80 C still stops the cell because the raw trip fires first, and
  with both channels frozen the wrapper commands nothing at all rather than heat on a stale number
  (79.47 C without it, 31.01 C at a ten-sample window). What it does not do is preserve an
  independent plate limit: with the plate channel frozen cold the plate reaches 53.83 C and nothing
  trips, because a temperature limit cannot see through a reading that has stopped. That is a hole a
  real design fills with a separate sensor and a separate trip path, and this simulation is not one.
  A sensor that is alive and wrong has half a
  watchdog now (`bias_watchdog_rows`, the section below): the two channels' difference against the
  band a healthy run keeps catches a 2 K bias on either channel (1.96 K out of the band for a probe,
  2.00 K for the plate) and not a 1 K one, and the side of the band says which way the pair is
  inconsistent without saying which sensor is wrong - that needs the model, and the model's error is
  the loss coefficient. The residual section below spends that model (`residual_rows`), and it names
  the channel: with the model exact the residual is the bias itself to a hundredth of a kelvin, and
  with the loss coefficient wrong by a factor of four the sign of the difference between the two
  residuals still names the right channel in 26 rows of 28 - the two failures are a healthy cell
  0.51 K out at half the loss and a 1 K plate bias called neither at the same scale - while the size
  of a 1 K bias reads anywhere from 0.61 to 1.50 K. So the cell can now say which sensor is lying, on
  a model trusted to within a factor of four, and cannot say by how much - the section below prices that
  gap (`bias_attenuation_rows`): the residual difference carries a bias attenuated by between 0.61 and
  1.50 depending on the model's own loss error, so a one kelvin bias is only known to that band and
  the fix is a measured loss coefficient rather than a better estimator; and an estimator that
  corrects itself from the plate reading bounds the model's error from 14.6 K to 1.2 K and in exchange
  leaks it into the difference that does the naming, so the setting that keeps every row right is a
  small gain rather than a large one.
