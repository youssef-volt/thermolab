"""Two-node thermal plant and three controllers. Units: seconds, degrees C, watts, joules."""
from dataclasses import dataclass

import math

import numpy as np

DT = 2.0
MAX_W = 95.0
AMBIENT = 22.0


#: Stefan-Boltzmann constant, W/m^2/K^4
SIGMA = 5.670374419e-8
#: the convective coefficient the loss coefficients above are read as, W/m^2/K. A plate that loses
#: 1.1 W/K to still air is 0.11 m^2 of surface at this coefficient, and that area is what the
#: radiation term uses - an assumption, stated rather than buried.
H_W_PER_M2K: float = 10.0
KELVIN = 273.15


@dataclass(frozen=True)
class Plant:
    plate_j_per_k: float = 140.0
    load_j_per_k: float = 200.0
    coupling_w_per_k: float = 5.0
    plate_loss_w_per_k: float = 1.1
    load_loss_w_per_k: float = 0.6
    #: the surfaces' emissivity for the radiation term, 0 to 1. Zero is the model every table in the
    #: README above was computed with: the loss to ambient is pure convection, linear in the
    #: temperature difference. An anodised aluminium plate is about 0.9.
    emissivity: float = 0.0
    #: what the radiating area is multiplied by. The area is not measured - it is the loss
    #: coefficient over ``H_W_PER_M2K`` - so this is the knob that says what the guess is worth.
    area_scale: float = 1.0
    #: what a fan does to the losses: both surfaces lose ``convection_scale`` times as fast to
    #: ambient. 1.0 is the still-air cell every table above uses.
    convection_scale: float = 1.0
    #: the exponent of the convective loss in the temperature difference. 1.0 is the linear model
    #: every table above was computed with; natural convection in air is nearer 1.25, and a
    #: controller tuned on the linear plant sees a different gain when it is not 1.
    convection_exponent: float = 1.0
    #: the temperature difference the convective coefficient is quoted at, K. The exponent changes the
    #: shape of the loss, not its size at the design point, so the coefficient is renormalised here:
    #: at this difference a plant with any exponent loses exactly what the linear one loses, and the
    #: only thing being varied is the curve either side of it.
    convection_reference_c: float = 28.0

    def convective_w(self, node_loss_w_per_k, delta_c):
        """The convective loss at a temperature difference, W, with the exponent applied."""
        n = self.convection_exponent
        if n == 1.0:
            return node_loss_w_per_k * delta_c
        scale = self.convection_reference_c ** (1.0 - n)
        return node_loss_w_per_k * scale * math.copysign(abs(delta_c) ** n, delta_c)

    def radiative_w_per_k(self, node_loss_w_per_k: float) -> float:
        """The radiation coefficient for a surface that convects ``node_loss_w_per_k``, W/K^4.

        ``eps sigma A``, with the area taken as the loss coefficient over the convective
        coefficient: the surface that loses that much to still air is that many square metres at
        ``H_W_PER_M2K``. The term is quartic in absolute temperature, which is why it is a
        coefficient here and a ``T^4 - Ta^4`` in the step rather than a linear loss.
        """
        if self.emissivity <= 0.0:
            return 0.0
        return self.emissivity * self.area_scale * SIGMA * (node_loss_w_per_k / H_W_PER_M2K)

    def step(self, x, watts, ambient_c, extraction_w=0.0):
        plate, load = x
        transfer = self.coupling_w_per_k * (plate - load)
        pt, at = plate + KELVIN, ambient_c + KELVIN
        lt = load + KELVIN
        dplate = (watts - transfer
                  - self.convection_scale * self.convective_w(self.plate_loss_w_per_k,
                                                              plate - ambient_c)
                  - self.radiative_w_per_k(self.plate_loss_w_per_k) * (pt ** 4 - at ** 4))
        dload = (transfer - extraction_w
                 - self.convection_scale * self.convective_w(self.load_loss_w_per_k,
                                                             load - ambient_c)
                 - self.radiative_w_per_k(self.load_loss_w_per_k) * (lt ** 4 - at ** 4))
        return np.array([plate + DT * dplate / self.plate_j_per_k,
                         load + DT * dload / self.load_j_per_k])

    def linear(self):
        """Exact discrete form of the Euler model, relative to nominal ambient."""
        a = np.column_stack([self.step(e, 0, 0) for e in np.eye(2)])
        b = self.step(np.zeros(2), 1, 0)
        return a, b

    def equilibrium(self, setpoint):
        """The temperatures and the heater power that hold a setpoint, radiation included.

        With radiation the two losses are quartic in temperature, so the state is a root rather
        than a ratio: the load is held at the setpoint and the plate sits above it by whatever the
        coupling carries, which is the same relation as before, and the power is then whatever the
        losses at those temperatures add up to.
        """
        load = setpoint - AMBIENT
        plate = load * (1.0 + self.load_loss_w_per_k / self.coupling_w_per_k)
        power = (self.convection_scale * self.convective_w(self.plate_loss_w_per_k, plate)
                 + self.convection_scale * self.convective_w(self.load_loss_w_per_k, load)
                 + self.radiative_w_per_k(self.plate_loss_w_per_k)
                 * ((plate + AMBIENT + KELVIN) ** 4 - (AMBIENT + KELVIN) ** 4)
                 + self.radiative_w_per_k(self.load_loss_w_per_k)
                 * ((load + AMBIENT + KELVIN) ** 4 - (AMBIENT + KELVIN) ** 4))
        return np.array([plate, load]), power


NOMINAL = Plant()


def cooldown(plant, start_c=60.0, target_c=40.0, ambient_c=AMBIENT, limit_s=7200.0):
    """How long the cell takes to fall from one temperature to another with the heater off.

    The heater cannot cool: with the element off the only path out is convection, so the fall is set
    by the plant's own losses and nothing else. This is the number the Limits' "cannot cool actively"
    is about, and the reason a fan is worth modelling as more convection rather than as an actuator.
    """
    x = np.array([start_c - ambient_c, start_c - ambient_c], dtype=float)
    t = 0.0
    while t < limit_s:
        x = plant.step(x, 0.0, 0.0)
        t += DT
        if x[1] <= target_c - ambient_c:
            return {"reached_s": t, "target_c": target_c, "start_c": start_c}
    return {"reached_s": None, "target_c": target_c, "start_c": start_c}


def cooldown_rows(scales=(1.0, 2.0, 4.0), start_c=60.0, target_c=40.0):
    """The cool-down time against how hard the air is being moved."""
    rows = []
    for scale in scales:
        plant = Plant(convection_scale=scale)
        out = cooldown(plant, start_c=start_c, target_c=target_c)
        hold_w = float(plant.equilibrium(target_c + 7.0)[1]) if False else float(
            plant.equilibrium(47.0)[1])
        rows.append({"convection_scale": scale, "reached_s": out["reached_s"],
                     "start_c": start_c, "target_c": target_c, "hold_47c_w": hold_w})
    return rows


def cooldown_markdown(rows):
    lines = ["| convection | cool-down from %.0f C to %.0f C | against still air |"
             " power to hold 47 C |" % (rows[0]["start_c"], rows[0]["target_c"]),
             "| ---: | ---: | ---: | ---: |"]
    base = rows[0]["reached_s"]
    for r in rows:
        got = r["reached_s"]
        lines.append("| %.0fx | %s | %s | %.1f W |" % (
            r["convection_scale"],
            ("%.0f s" % got) if got is not None else "over two hours",
            ("%.0f%%" % (100.0 * got / base)) if got is not None else "-",
            r["hold_47c_w"]))
    return "\n".join(lines)


@dataclass(frozen=True)
class GradientPlant:
    """The same plate split into a core and an edge, so a spatial gradient can exist.

    The lumped plate is one node, so its temperature is the average of the heater's neighbourhood and
    the rim. A real plate has a centre that runs hotter than its edge, and the split is set by how
    well the material conducts sideways: here by ``core_to_edge_w_per_k``. The rest of the plant is
    the same as ``Plant``: the core feeds the load through ``coupling_w_per_k``, the edge loses to
    ambient through the plate's own loss, and the load loses through its own. The plate's capacitance
    is divided between the two nodes, so the total stored heat at a given average temperature is the
    same as the lumped model's.
    """

    core_fraction: float = 0.6
    core_to_edge_w_per_k: float = 12.0
    base: Plant = NOMINAL

    def step(self, x, watts, ambient_c, extraction_w=0.0):
        core, edge, load = x
        b = self.base
        cap_core = b.plate_j_per_k * self.core_fraction
        cap_edge = b.plate_j_per_k * (1.0 - self.core_fraction)
        side = self.core_to_edge_w_per_k * (core - edge)
        transfer = b.coupling_w_per_k * (core - load)
        dcore = watts - side - transfer
        dedge = side - b.plate_loss_w_per_k * (edge - ambient_c)
        dload = transfer - extraction_w - b.load_loss_w_per_k * (load - ambient_c)
        return np.array([core + DT * dcore / cap_core, edge + DT * dedge / cap_edge,
                         load + DT * dload / b.load_j_per_k])

    def settle(self, watts, ambient_c=AMBIENT, steps=20000):
        """Integrate to steady state at a fixed power and return (core, edge, load)."""
        x = np.array([ambient_c, ambient_c, ambient_c])
        for _ in range(steps):
            x = self.step(x, watts, ambient_c)
        return x


@dataclass(frozen=True)
class RingPlate:
    """The plate as a radial chain of rings, so the split's two nodes can be checked for being two.

    ``SplitPlate`` is a core and an edge, and the Limits say the single-node tables are optimistic by a
    few kelvin because of it. Two nodes is a choice, not a measurement, so this is the same plate cut
    into ``rings`` equal-area rings instead: each ring has ``1/rings`` of the plate's capacitance and
    the same share of its loss to ambient, ring 0 takes the heater, and the load is coupled to ring 0
    the way ``SplitPlate`` couples it to the core. Conduction between neighbouring rings is the
    radial one, ``2 pi k t / ln(r[i+1] / r[i])``, and the radius cancels out of the ratio, so the
    conductances depend only on the ring index:

        G_i = 2 pi k t / ln(sqrt((i + 1) / i))

    At two rings that is exactly ``plate_conduction_w_per_k`` with ``core_fraction = 0.5``, which is
    the check that says this model and the split are the same physics cut two ways.
    """

    rings: int = 6
    base: Plant = NOMINAL
    k_w_per_mk: float = 200.0
    thickness_m: float = 0.003
    #: where the plate loses to ambient: "area" spreads it over every ring's share of the area, which
    #: is what a plate does, and "rim" puts all of it on the outer ring, which is what GradientPlant
    #: assumes. At two rings and "rim" the two models are the same equations.
    loss_at: str = "area"
    #: explicit Euler sub-steps per ``DT``: the inner rings are stiff (a few joules per kelvin against
    #: ten watts per kelvin) and one step of two seconds diverges
    substeps: int = 40

    def conductances(self):
        return [2.0 * math.pi * self.k_w_per_mk * self.thickness_m
                / math.log(math.sqrt((i + 1.0) / i)) for i in range(1, self.rings)]

    def step(self, x, watts, ambient_c, extraction_w=0.0):
        b = self.base
        n = self.rings
        cap = b.plate_j_per_k / n
        if self.loss_at == "rim":
            loss = np.zeros(n)
            loss[-1] = b.plate_loss_w_per_k
        else:
            loss = np.full(n, b.plate_loss_w_per_k / n)
        g = self.conductances()
        h = DT / self.substeps
        plate = np.array(x[:n], dtype=float)
        load = float(x[n])
        for _ in range(self.substeps):
            d = np.zeros(n)
            d[0] = watts - g[0] * (plate[0] - plate[1])
            for i in range(1, n - 1):
                d[i] = g[i - 1] * (plate[i - 1] - plate[i]) - g[i] * (plate[i] - plate[i + 1])
            d[n - 1] = g[n - 2] * (plate[n - 2] - plate[n - 1])
            d = d - loss * (plate - ambient_c)
            transfer = b.coupling_w_per_k * (plate[0] - load)
            d[0] -= transfer
            dload = transfer - extraction_w - b.load_loss_w_per_k * (load - ambient_c)
            plate = plate + h * d / cap
            load = load + h * dload / b.load_j_per_k
        return np.append(plate, load)

    def settle(self, watts, ambient_c=AMBIENT, steps=40000):
        x = np.full(self.rings + 1, float(ambient_c))
        for _ in range(steps):
            x = self.step(x, watts, ambient_c)
        return x


#: the plate every table in this repository assumes: aluminium, 3 mm, 140 J/K of it
ALUMINIUM_K_W_PER_MK: float = 200.0
ALUMINIUM_DENSITY_KG_M3: float = 2700.0
ALUMINIUM_HEAT_J_PER_KG_K: float = 900.0
STEEL_K_W_PER_MK: float = 50.0
STEEL_DENSITY_KG_M3: float = 7850.0
STEEL_HEAT_J_PER_KG_K: float = 490.0


def plate_conduction_w_per_k(k_w_per_mk: float = ALUMINIUM_K_W_PER_MK, thickness_m: float = 0.003,
                             core_fraction: float = 0.6) -> float:
    """Sideways conduction from the plate's core to its rim, W/K, from the geometry.

    The plate is a disc of radius ``r_o`` and thickness ``t``, the heater covers a core of radius
    ``r_c``, and heat leaving the core for the rim crosses a cylindrical shell:
    ``G = 2 pi k t / ln(r_o / r_c)``. With the split set as a fraction of the plate's *area* - which
    is what ``core_fraction`` is, since the capacitance of a uniform plate is proportional to its
    area - ``r_o / r_c = 1 / sqrt(core_fraction)``, and the radius cancels:

        G = 2 pi k t / ln(1 / sqrt(core_fraction)) = 24.6 k t  at 0.6

    So the conductance the gradient section used to sweep is not a free number: it is the plate's
    conductivity times its thickness, and nothing else, as long as the plate is uniform and the split
    is by area. A 3 mm aluminium plate is 14.8 W/K; the same plate in steel is 3.7.
    """
    if k_w_per_mk <= 0.0 or thickness_m <= 0.0:
        raise ValueError("a plate needs a positive conductivity and thickness")
    if not 0.0 < core_fraction < 1.0:
        raise ValueError("the core has to be a fraction of the plate")
    return 2.0 * math.pi * k_w_per_mk * thickness_m / math.log(1.0 / math.sqrt(core_fraction))


def saturate(watts):
    return float(np.clip(watts, 0.0, MAX_W))


class PID:
    def __init__(self, plant=NOMINAL):
        self.plant = plant
        self.integral = 0.0
        self.last_load = None
        self.derivative = 0.0

    def update(self, readings, target):
        _, feed = self.plant.equilibrium(target)
        load = readings[1]
        if self.last_load is not None:
            rate = (load - self.last_load) / DT
            self.derivative = 0.8 * self.derivative + 0.2 * rate
        self.last_load = load
        err = target - load
        base = feed + 8.0 * err - 30.0 * self.derivative
        raw = base + self.integral
        if 0.0 < raw < MAX_W or (raw >= MAX_W and err < 0) or (raw <= 0 and err > 0):
            self.integral += 0.035 * err * DT
        return saturate(base + self.integral)


def lqr(a, b, q, r):
    """Iterate the discrete Riccati equation for one input."""
    b = b[:, None]
    p = q.copy()
    for _ in range(12000):
        gain = (b.T @ p @ a) / (r + (b.T @ p @ b).item())
        nxt = q + a.T @ p @ (a - b @ gain)
        if np.max(np.abs(nxt - p)) < 1e-8:
            return gain[0]
        p = nxt
    raise RuntimeError('Riccati iteration did not converge')


class LQI:
    def __init__(self, plant=NOMINAL):
        self.plant = plant
        a, b = plant.linear()
        aa = np.block([[a, np.zeros((2, 1))], [np.array([[0., DT]]), np.ones((1, 1))]])
        self.k = lqr(aa, np.r_[b, 0.0], np.diag([0.15, 12.0, 0.004]), 0.20)
        self.integral = 0.0

    def update(self, readings, target):
        target_state, feed = self.plant.equilibrium(target)
        err = readings - AMBIENT - target_state
        base = feed - self.k[:2] @ err
        raw = base - self.k[2] * self.integral
        if 0.0 < raw < MAX_W or (raw >= MAX_W and err[1] > 0) or (raw <= 0 and err[1] < 0):
            self.integral += DT * err[1]
        return saturate(base - self.k[2] * self.integral)


class MPC:
    """Receding-horizon linear control with hard heater box limits and a power-slew penalty.

    ``plate_guard_c`` is the plate temperature the heater will not push past: the command is capped
    at the watts that would take the plate there in one step, using the plant's own energy balance.
    It is a one-step guard rather than a horizon constraint, which is what the section on it measures
    - it is a bound the controller enforces, not a proof that the peak stays under it. With a lagged
    probe it acts on a temperature that is several kelvin behind the plate, which is what
    ``guard_lead_s`` is for: the guard is then given the temperature the probe is heading for.
    """
    def __init__(self, plant=NOMINAL, horizon=45, plate_guard_c=None, iterations=35,
                 guard_lead_s=0.0, guard_filter_s=0.0, plate_limit_c=None, plate_weight=0.0,
                 limit_lead_s=0.0, limit_filter_s=0.0):
        self.plate_guard_c = plate_guard_c
        #: a soft constraint on the plate temperature over the whole horizon, rather than the one-step
        #: cap above: every predicted step that lands above ``plate_limit_c`` is penalised by
        #: ``plate_weight`` times its square, and the penalty is added to the gradient the projected
        #: gradient solve already uses. It is soft because the projection is a box on the heater, and a
        #: hard state constraint would need a projection onto a polyhedron that this solver does not
        #: have. What it buys is that the plan sees the peak coming instead of only the next step.
        self.plate_limit_c = plate_limit_c
        self.plate_weight = float(plate_weight)
        #: the lag the constraint's own state estimate is told about. The constraint is only as good as
        #: the state it starts from, and a lagged probe gives it a state several kelvin cold - the same
        #: blindness the one-step guard has, for the same reason. This is the same lead the guard takes,
        #: on a separate estimate so the two can be priced apart.
        self.limit_lead_s = float(limit_lead_s)
        self.limit_filter_s = float(limit_filter_s)
        self._limit_prev = None
        self._limit_rate = None
        #: the guard acts on the probe's reading, or on what the probe is heading for. A first-order
        #: lag has an exact inverse, so ``T + tau dT/dt`` is the temperature the probe will read in one
        #: tau; ``guard_lead_s`` is that tau and ``guard_filter_s`` smooths the difference it rides on,
        #: which is the same trade the lead compensator makes on the control path.
        self.guard_lead_s = float(guard_lead_s)
        self.guard_filter_s = float(guard_filter_s)
        self._guard_prev = None
        self._guard_rate = None
        #: projected-gradient iterations per solve. The solve is approximate and this is the knob
        #: that sets how approximate: the Limits said so and nothing priced it until the section on
        #: the iteration count, which sweeps it against a solve that is converged for practical
        #: purposes.
        self.iterations = int(iterations)
        self.plant = plant
        self.a, b = plant.linear()
        self.horizon = horizon
        self.f = np.vstack([np.linalg.matrix_power(self.a, k + 1) for k in range(horizon)])
        self.g = np.zeros((2 * horizon, horizon))
        impulse = [np.linalg.matrix_power(self.a, k) @ b for k in range(horizon)]
        for j in range(horizon):
            self.g[2*j:, j] = np.array(impulse[:horizon-j]).ravel()
        self.weights = np.tile([0.25, 16.0], horizon)
        d = np.eye(horizon) - np.eye(horizon, k=-1)
        self.slew = 0.18 * d.T @ d
        self.h = self.g.T @ (self.weights[:, None] * self.g) + 0.05 * np.eye(horizon) + self.slew
        #: the plate rows of the free and forced responses, for the horizon constraint
        self.g_plate = self.g[0::2, :]
        self.inv_lip = 1.0 / np.linalg.eigvalsh(self.h)[-1]
        self.u = np.zeros(horizon)
        self.last = 0.0

    def update(self, readings, target):
        target_state, feed = self.plant.equilibrium(target)
        e = self.f @ (readings - AMBIENT) - np.tile(target_state, self.horizon)
        c = self.g.T @ (self.weights * e) - 0.05 * feed
        c[0] -= 0.18 * self.last
        #: the plate temperature the plan predicts with no further heat, which the constraint adds to.
        #: The state it starts from is the reading, or the temperature the reading is heading for when
        #: the constraint is told the lag - the derivative is a backward difference or a filter of it,
        #: exactly as the guard's is, and for the same reason: a raw difference over one 1 s sample
        #: turns 0.15 K of reading noise into 4.5 K of estimate at a 30 s tau.
        state = np.asarray(readings, dtype=float) - AMBIENT
        if self.limit_lead_s > 0.0:
            if self._limit_prev is None:
                self._limit_prev = state.copy()
                self._limit_rate = np.zeros_like(state)
            else:
                raw = (state - self._limit_prev) / DT
                if self.limit_filter_s > 0.0:
                    a = 1.0 - math.exp(-DT / self.limit_filter_s)
                    self._limit_rate = self._limit_rate + a * (raw - self._limit_rate)
                else:
                    self._limit_rate = raw
                self._limit_prev = state.copy()
            state = state + self.limit_lead_s * self._limit_rate
        free_plate = (self.f @ state)[0::2]
        z = self.u.copy()
        for i in range(1, self.iterations + 1):
            prev = self.u
            grad = self.h @ z + c
            if self.plate_limit_c is not None and self.plate_weight:
                over = np.maximum(0.0, AMBIENT + free_plate + self.g_plate @ z
                                  - self.plate_limit_c)
                grad = grad + self.plate_weight * (self.g_plate.T @ over)
            self.u = np.clip(z - self.inv_lip * grad, 0, MAX_W)
            z = self.u + (i - 1) / (i + 2) * (self.u - prev)
        self.last = float(self.u[0])
        self.u = np.r_[self.u[1:], self.u[-1]]
        if self.plate_guard_c is not None:
            self.last = min(self.last, self._guard(readings))
        return self.last

    def _guard_readings(self, readings):
        """What the guard acts on: the probe's reading, or the temperature it is heading for.

        ``T_est = T_meas + tau dT/dt`` with the derivative a backward difference over one sample, or a
        first-order filter of it when ``guard_filter_s`` is set - the reading noise is 0.15 K, and a
        raw difference over one 1 s sample turns that into 0.15 K/s, which times a 30 s tau is 4.5 K of
        estimate riding on noise. Both channels are estimated: they come from the same lagged sensor.
        """
        r = np.asarray(readings, dtype=float)
        if self.guard_lead_s <= 0.0:
            return r
        if self._guard_prev is None:
            self._guard_prev = r.copy()
            self._guard_rate = np.zeros_like(r)
        else:
            raw = (r - self._guard_prev) / DT
            if self.guard_filter_s > 0.0:
                a = 1.0 - math.exp(-DT / self.guard_filter_s)
                self._guard_rate = self._guard_rate + a * (raw - self._guard_rate)
            else:
                self._guard_rate = raw
            self._guard_prev = r.copy()
        return r + self.guard_lead_s * self._guard_rate

    def _guard(self, readings):
        """Watts that hold the plate at the guard temperature over one step, from its own balance."""
        seen = self._guard_readings(readings)
        plate = seen[0] - AMBIENT
        load = seen[1] - AMBIENT
        b = self.plant
        transfer = b.coupling_w_per_k * (plate - load)
        loss = b.plate_loss_w_per_k * plate
        room = (self.plate_guard_c - AMBIENT) - plate
        return max(0.0, room * b.plate_j_per_k / DT + transfer + loss)


class PIDPlate(PID):
    """PID plus the plate channel the two-state controllers get.

    The Limits say the two-state controllers use both simulated sensor channels while PID uses the
    load channel, which makes the comparison between them partly a comparison of information. This is
    the same PID law with a proportional term on the plate's own error added to its output, so what the
    second sensor is worth can be read off rather than assumed. ``k_plate = 0`` is exactly PID.
    """

    def __init__(self, plant=NOMINAL, k_plate=4.0):
        super().__init__(plant)
        self.k_plate = float(k_plate)

    def update(self, readings, target):
        target_state, _ = self.plant.equilibrium(target)
        plate_err = readings[0] - AMBIENT - target_state[0]
        return saturate(super().update(readings, target) - self.k_plate * plate_err)


CONTROLLERS = {'PID': PID, 'LQI': LQI, 'MPC': MPC}


class SensorLag:
    """A first-order lag on both channels: a thermistor's own response time, which the model omits.

    A probe does not report the temperature it is touching, it reports where it has got to. The lag
    is discretised exactly for a step held over one sample: alpha = 1 - exp(-DT / tau), so the state
    at the end of a sample is the input's, not Euler's approximation of it. tau = 0 is the published
    model, with the sensor reading the node it is attached to.
    """

    def __init__(self, tau_s=0.0):
        self.tau_s = float(tau_s)
        self.alpha = 0.0 if self.tau_s <= 0 else 1.0 - np.exp(-DT / self.tau_s)
        self.state = None

    def __call__(self, truth):
        if self.alpha <= 0.0:
            return np.array(truth, dtype=float)
        if self.state is None:
            self.state = np.array(truth, dtype=float)
        self.state = self.state + self.alpha * (np.asarray(truth, dtype=float) - self.state)
        return self.state.copy()


class ActuatorLag:
    """What the heater does with the watts it is asked for, which the model assumes is instant.

    A cartridge heater has its own thermal mass, so the element reaches the commanded power over a
    few seconds rather than at once, and a drive that switches on a sample boundary adds dead time on
    top: the element sees nothing until the command has propagated. Both are here - a first-order lag
    discretised exactly for a command held over one sample, and whole samples of dead time in front
    of it. tau = 0 and delay = 0 is the published model, where the plant receives the command as
    computed.
    """

    def __init__(self, tau_s=0.0, delay_s=0.0):
        self.tau_s = float(tau_s)
        self.alpha = 0.0 if self.tau_s <= 0 else 1.0 - np.exp(-DT / self.tau_s)
        self.samples = max(0, int(round(float(delay_s) / DT)))
        self.state = None
        self.queue = []

    def __call__(self, watts):
        w = float(watts)
        if self.samples:
            self.queue.append(w)
            w = self.queue.pop(0) if len(self.queue) > self.samples else 0.0
        if self.alpha > 0.0:
            if self.state is None:
                self.state = w
            self.state = self.state + self.alpha * (w - self.state)
            w = self.state
        return w


class TimeProportioned:
    """The heater is a switch, not a valve: what a duty cycle does to a continuous command.

    Every table in this repository gives the element the watts the controller computed. A real heater
    is switched - a relay, an SSR, or a triac - and the firmware turns a continuous command into a
    fraction of a fixed window: on for ``on`` samples out of ``samples``, repeated. The average power
    is then right to one sample of the window and the instantaneous power is either zero or the full
    element, so the temperature ripples around the setpoint at the window frequency.

    Two knobs, both of which a real drive has: ``period_s`` is the window, and ``min_on_s`` is the
    shortest on-time the switch allows (a mechanical relay needs tens of milliseconds just to close).
    A minimum on-time means a small command is delivered as a burst and then nothing, which is why a
    controller near the bottom of its range sees more ripple than one at half power.

    ``period_s = 0`` returns the command untouched, which is the model every other section uses.
    """

    def __init__(self, period_s=0.0, max_w=MAX_W, min_on_s=0.0):
        self.period_s = float(period_s)
        self.samples = max(1, int(round(self.period_s / DT))) if self.period_s > 0 else 1
        self.max_w = float(max_w)
        self.min_on_s = float(min_on_s)
        self._count = 0
        self._on = 0

    def __call__(self, watts):
        if self.period_s <= 0.0:
            return float(watts)
        if self._count % self.samples == 0:
            frac = min(max(float(watts) / self.max_w, 0.0), 1.0)
            on = int(round(frac * self.samples))
            # the minimum on-time applies to any command that asks for anything at all, including one
            # that rounds to no samples: that case is exactly what the knob is for, and requiring
            # ``on`` here made it a no-op for the small commands it exists to model
            if frac > 0.0 and self.min_on_s > 0.0:
                on = max(on, int(math.ceil(self.min_on_s / DT)))
                on = min(on, self.samples)
            self._on = on
        on = self._count % self.samples < self._on
        self._count += 1
        return self.max_w if on else 0.0

    def quantization_w(self) -> float:
        """The power step the window can express, W: one sample of the element."""
        return self.max_w / self.samples if self.period_s > 0 else 0.0


class Cutout:
    """Firmware's last line: cut the element when a sensed temperature passes a limit.

    Every table in this repository is about control, and none of them is about the thing a real heater
    has and a simulation does not: a thermostat that removes the power whatever the controller wants.
    It is a switch with hysteresis, because a switch without one chatters - cut at the limit, on again
    a sample later - so the two knobs are the limit and the band.

    ``channel`` is which reading it watches: 0 is the plate, 1 is the load. A real probe is on the
    load, so that is the default, and the point of the table it is measured in is that the plate is
    what the limit is for and the probe is what the cutout can see.
    """

    def __init__(self, inner, limit_c=60.0, hysteresis_c=2.0, channel=1, channels=None):
        self.inner = inner
        self.limit_c = float(limit_c)
        self.hysteresis_c = float(hysteresis_c)
        self.channel = int(channel)
        #: the readings this switch watches. One channel is the default and is what every published
        #: table uses; more than one is a voted cutout, and it takes the highest of them, because a
        #: safety switch that a single stuck-low probe can blind is not a safety switch
        self.channels = tuple(int(c) for c in (channels if channels is not None else (channel,)))
        self.tripped = False
        self.trips = 0
        self.off_samples = 0

    def update(self, readings, target):
        wanted = self.inner.update(readings, target)
        sensed = float(max(readings[c] for c in self.channels))
        if self.tripped:
            if sensed <= self.limit_c - self.hysteresis_c:
                self.tripped = False
        elif sensed >= self.limit_c:
            self.tripped = True
            self.trips += 1
        if self.tripped:
            self.off_samples += 1
            return 0.0
        return wanted


class LeadCompensated:
    """A controller fed an estimate of the temperature the probe has not reached yet.

    The sensor section measures what a lagged probe costs, and the Limits say nothing here compensates
    for it. This is the cheapest compensation there is: a first-order lag has an exact inverse, so the
    probe's reading plus its own rate of change times the lag is the temperature the probe is heading
    for. ``T_est = T_meas + tau dT/dt``, with the derivative taken as a backward difference over one
    sample, or through a first-order filter of ``filter_tau_s`` when the raw difference is too noisy.

    It is a model-based estimate and it is only as good as the assumed tau: give it the wrong one and
    it corrects by the wrong amount, which is why the section that uses it sweeps the assumption.
    """

    def __init__(self, inner, tau_s, filter_tau_s=0.0):
        self.inner = inner
        self.tau_s = float(tau_s)
        self.filter_tau_s = float(filter_tau_s)
        self._prev = None
        self._rate = None

    def update(self, readings, target):
        r = np.asarray(readings, dtype=float)
        if self._prev is None:
            self._prev = r.copy()
            self._rate = np.zeros_like(r)
        else:
            raw = (r - self._prev) / DT
            if self.filter_tau_s > 0.0:
                a = 1.0 - math.exp(-DT / self.filter_tau_s)
                self._rate = self._rate + a * (raw - self._rate)
            else:
                self._rate = raw
            self._prev = r.copy()
        estimate = r + self.tau_s * self._rate
        return self.inner.update(estimate, target)


class DegradedMode:
    """Keep the cell running on the sensor that still works. This is not a safety device.

    The watchdog names a channel that has stopped moving, and the OR vote stops the cell whichever
    way the probe failed. This wrapper is the other choice: it feeds the surviving reading into both
    slots so the controller keeps a live signal, and the cell keeps making parts on one sensor.

    What it is not, and must not be read as:

    - It is not an independent overtemperature trip. It substitutes for the *controller's* input, so
      it must be wrapped by the cutout and never the other way round: ``Cutout(DegradedMode(...))``
      leaves the switch watching the raw readings, and ``DegradedMode(Cutout(...))`` would feed the
      switch a substituted number. If the plate channel is the one that froze, the raw reading is
      still cold and no temperature limit can see the plate through it - the substitution does not
      fix that and cannot be made to.
    - It is not a pattern for a real interlock, and it is not an assurance that the cell is safe
      while it runs. A real heater's independent trip is a separate sensor and a separate path, and
      this is a simulation of neither.

    ``window`` is how many samples a channel's movement is judged over and ``dead_band_k`` is what
    counts as movement: the reading noise is 0.15 K, so a live channel moves about 0.21 K sample to
    sample and a frozen one moves nothing. When every channel has stopped the wrapper commands
    nothing at all and raises ``stopped``: with no live information the one thing it will not do is
    keep heating.
    """

    def __init__(self, inner, window=50, dead_band_k=0.02):
        self.inner = inner
        self.window = int(window)
        self.dead_band_k = float(dead_band_k)
        self.history: list[tuple[float, ...]] = []
        self.dead: tuple[int, ...] = ()
        self.switched_at: int | None = None
        self.stopped = False
        self.samples = 0

    def update(self, readings, target):
        readings = np.array(readings, dtype=float)
        self.history.append(tuple(float(r) for r in readings))
        if len(self.history) > self.window:
            self.history.pop(0)
        if len(self.history) >= self.window:
            dead = []
            for c in range(len(readings)):
                col = [h[c] for h in self.history]
                movement = sum(abs(b - a) for a, b in zip(col, col[1:])) / max(len(col) - 1, 1)
                if movement < self.dead_band_k:
                    dead.append(c)
            alive = [c for c in range(len(readings)) if c not in dead]
            self.stopped = not alive
            if self.stopped:
                #: no channel is measuring anything: command nothing rather than heat on a stale
                #: number. This is the one case the wrapper refuses to act in.
                self.dead = tuple(dead)
                self.samples += 1
                return 0.0
            if dead:
                if self.switched_at is None:
                    self.switched_at = self.samples
                self.dead = tuple(dead)
                for c in dead:
                    readings[c] = readings[alive[0]]
            else:
                self.dead = ()
        self.samples += 1
        return self.inner.update(readings, target)


def simulate(controller, scenario, seed=0, sensor_tau_s=0.0, actuator_tau_s=0.0,
             actuator_delay_s=0.0, command_lead_tau_s=0.0, proportion_period_s=0.0,
             min_on_s=0.0, sensor_noise_k=0.15, plant_override=None, sensor_fault=None,
             readings_out=None):
    """Same noisy sensors and disturbances for all controllers within a paired trial.

    ``proportion_period_s`` switches the element on a duty cycle of that window instead of handing it
    the continuous command, which is what a relay or an SSR does; zero leaves the command alone.

    ``sensor_noise_k`` is the standard deviation of the reading noise on both channels, K. Every
    published table uses 0.15 K and nothing above it; the sweep that prices the choice is in the
    README, and it exists because the noise is what a derivative acts on.

    ``sensor_fault`` is a sensor that has failed rather than drifted: ``{"channel": 1, "value": 30.0}``
    makes that channel read that number from the first sample on, noise and lag included in the value
    and nothing else. A list of those dicts fails more than one channel at once, which is the case a
    degraded-mode controller has to answer for when every channel has stopped. It is the failure a cutout exists to survive, and the one a cutout on a single
    probe cannot: a probe reading low is a probe that says the load is cold while the plate cooks.

    ``readings_out`` is a list to append the two sensor readings to, sample by sample. The trace
    carries the plant's own states, which is what the tables are scored on; a watchdog watches the
    readings, and a reading that has stopped moving is not visible in the trace at all.

    ``command_lead_tau_s`` pre-shapes the controller's own output before the actuator sees it: the
    heater's first-order lag has the same exact inverse as the probe's, so a command of
    ``w + tau dw/dt`` makes the element arrive where the controller wanted it a lag earlier. It is the
    actuator half of the compensation the sensor section does, and the dead time in front of the lag
    cannot be inverted at all - a sample of delay is information the controller does not have yet.
    """
    rng = np.random.default_rng(seed)
    sensor = SensorLag(sensor_tau_s)
    actuator = ActuatorLag(actuator_tau_s, actuator_delay_s)
    proportion = TimeProportioned(proportion_period_s, MAX_W, min_on_s)
    t = DT * np.arange(451)
    loads = {
        'nominal': (NOMINAL, np.full(t.shape, AMBIENT), np.zeros_like(t)),
        'draft': (NOMINAL, AMBIENT - 5.0 * (t >= 450), np.zeros_like(t)),
        'cold load': (Plant(load_j_per_k=265, coupling_w_per_k=4.2),
                      np.full(t.shape, AMBIENT), 38.0 * ((t >= 470) & (t < 530))),
    }
    plant, ambient, extraction = loads[scenario]
    if plant_override is not None:
        # the scenario's disturbance and ambient stay; only the physics the controller faces changes
        plant = plant_override
    x = np.array([AMBIENT, AMBIENT])
    # ``controller`` is a name in CONTROLLERS, or a callable that builds one, so a variant with a
    # different parameter can be run through the same simulation
    factory = CONTROLLERS[controller] if isinstance(controller, str) else controller
    control = factory()
    prev_wanted = None
    trace = []
    for k, ts in enumerate(t):
        target = 47.0 if ts < 700 else 42.0
        readings = sensor(x) + rng.normal(0, sensor_noise_k, 2)
        if sensor_fault is not None:
            #: one failed channel, or a list of them: two sensors can fail in the same run, and the
            #: case where every channel has stopped is one the degraded mode has to answer for
            faults = sensor_fault if isinstance(sensor_fault, (list, tuple)) else (sensor_fault,)
            for fault in faults:
                ch = int(fault["channel"])
                if "bias" in fault:
                    #: a sensor that is alive and wrong: it keeps tracking, with an offset. The
                    #: difference between the two channels moves by the bias, which is what a
                    #: watchdog can see; which channel it is on is not in that difference.
                    readings[ch] = float(readings[ch]) + float(fault["bias"])
                else:
                    readings[ch] = float(fault["value"])
        if readings_out is not None:
            readings_out.append(np.array(readings, dtype=float))
        wanted = control.update(readings, target)
        if command_lead_tau_s > 0.0:
            if prev_wanted is not None:
                wanted = wanted + command_lead_tau_s * (wanted - prev_wanted) / DT
            prev_wanted = wanted
            wanted = float(np.clip(wanted, 0.0, MAX_W))
        watts = proportion(actuator(wanted))
        trace.append([ts, target, *x, watts, extraction[k], ambient[k]])
        if k + 1 < len(t):
            x = plant.step(x, watts, ambient[k], extraction[k])
    return np.array(trace)


def metrics(trace):
    t, target, plate, load, watts, _, _ = trace.T
    err = load - target
    heat = t < 450
    in_band = np.flatnonzero((load >= 46.0) & heat)
    return {'mean_abs_error_c': float(np.mean(np.abs(err))),
            'initial_overshoot_c': max(0.0, float(np.max(err[heat]))),
            'first_within_1c_s': float(t[in_band[0]]) if len(in_band) else None,
            'plate_peak_c': float(np.max(plate)),
            'heater_wh': float(np.sum(watts[:-1]) * DT / 3600),
            'saturated_pct': float(100 * np.mean((watts[:-1] < 1e-6) | (watts[:-1] > MAX_W - 1e-6)))}


def radiation_table(setpoint_c: float = 47.0, emissivities=(0.0, 0.3, 0.9),
                    convection_scales=(1.0, 2.0, 4.0)) -> list[dict]:
    """What radiation costs: the hold power and the fall time, against the convective-only model.

    The plant loses to ambient by convection alone, linearly, which is what every table above is
    computed with. A real plate also radiates, and at these temperatures that is not a small term:
    ``eps sigma A (T^4 - Ta^4)`` at 50 C is comparable to the convective loss the coefficients encode,
    because the quartic grows faster than the linear term. This walks the emissivity and the fan
    together, since the fan scales only the convective half - which is the part worth knowing when a
    design is already close to the element's limit.
    """
    rows = []
    for eps in emissivities:
        for scale in convection_scales:
            plant = Plant(emissivity=eps, convection_scale=scale)
            x, power = plant.equilibrium(setpoint_c)
            fall = cooldown(plant, 60.0, 40.0)
            rows.append({"emissivity": eps, "convection_scale": scale,
                         "hold_power_w": float(power),
                         "fits_element": bool(power <= MAX_W),
                         "cooldown_s": fall["reached_s"],
                         "plate_rise_k": float(x[0])})
    return rows


#: what the radiating area is multiplied by in the table below: the area is a guess, so it is swept
#: by the same factor of two either way that a fittings database is guessed to.
AREA_SCALES = (0.5, 1.0, 2.0)


def area_table(setpoint_c: float = 47.0, scales=AREA_SCALES, emissivity: float = 0.9) -> list[dict]:
    """What the assumed radiating area is worth, in the power the element has to find.

    The radiation term needs an area, and this package has no measured one: it takes the plate's
    loss coefficient over ``H_W_PER_M2K``, which is a convective coefficient somebody chose. Halving
    that coefficient doubles the area and doubles what radiates. The Limits said the assumption was
    stated rather than buried; this says what it costs.
    """
    rows = []
    for scale in scales:
        plant = Plant(emissivity=emissivity, area_scale=scale)
        x, power = plant.equilibrium(setpoint_c)
        bare = Plant(emissivity=0.0)
        _, power_bare = bare.equilibrium(setpoint_c)
        fall = cooldown(plant, 60.0, 40.0)
        rows.append({"area_scale": scale, "hold_power_w": float(power),
                     "hold_bare_w": float(power_bare),
                     "fits_element": bool(power <= MAX_W),
                     "cooldown_s": fall["reached_s"]})
    return rows


def area_markdown(rows) -> str:
    out = ["| Radiating area | Hold at 47 C (W) | Convective-only (W) | Inside the 95 W element | 60 to 40 C (s) |",
           "| ---: | ---: | ---: | :--- | ---: |"]
    for r in rows:
        out.append("| %.1fx | %.1f | %.1f | %s | %.0f |" % (
            r["area_scale"], r["hold_power_w"], r["hold_bare_w"],
            "yes" if r["fits_element"] else "no", r["cooldown_s"]))
    return "\n".join(out)


def radiation_markdown(rows) -> str:
    lines = ["| Emissivity | Convection | Hold at 47 C (W) | Inside the 95 W element | 60 to 40 C (s) |",
             "| ---: | ---: | ---: | :--- | ---: |"]
    for r in rows:
        lines.append("| %.1f | %.1fx | %.1f | %s | %.0f |" % (
            r["emissivity"], r["convection_scale"], r["hold_power_w"],
            "yes" if r["fits_element"] else "no", r["cooldown_s"]))
    return "\n".join(lines)
