"""Closed-loop simulation of one scenario: port of src/sim/run_simulation.m.

The plant runs at 100 kHz and the controller at 10 kHz. The controller's
output is applied one control period later, as on a microcontroller that
updates the PWM compare registers at the next period.
"""
import math
from typing import Dict

import numpy as np

from .controller import CController
from .plant import Plant, PlantParams, grid_source, inv_clarke
from .scenarios import Scenario, scenario_inputs

LOG_SIGNALS = ("vdc", "chop", "P", "Q", "theta", "theta_g", "f", "f_grid",
               "u_pos", "id", "iq", "id_ref", "iq_ref", "frt")


def run_simulation(sc: Scenario, ctrl: CController, P: PlantParams = PlantParams()) -> Dict[str, np.ndarray]:
    """Run one scenario with the given controller; returns the signal log."""
    ctrl.reset()
    plant = Plant(P, sc.SCR)
    n = round(sc.Tend / P.Ts)

    log = {name: [0.0] * n for name in LOG_SIGNALS}
    v_abc = [None] * n
    ig_abc = [None] * n

    m_apply = (0.0, 0.0)
    theta_src = 0.0   # source angle without phase offset [rad]
    two_pi_h = 2 * math.pi * P.h

    for k in range(n):
        t = k * P.Ts
        inp = scenario_inputs(sc, t)

        # Sample, then run the controller
        v_ab, i1_ab, i2_ab = plant.meas()
        y = ctrl.step(i1_ab, v_ab, plant.vdc, inp.q, inp.enable)

        log["vdc"][k] = plant.vdc
        log["chop"][k] = plant.chop
        v_abc[k] = inv_clarke(*v_ab)
        ig_abc[k] = inv_clarke(*i2_ab)
        log["P"][k] = 1.5 * (v_ab[0] * i2_ab[0] + v_ab[1] * i2_ab[1])
        log["Q"][k] = 1.5 * (v_ab[1] * i2_ab[0] - v_ab[0] * i2_ab[1])
        log["theta"][k] = y.theta
        log["theta_g"][k] = theta_src + inp.phi
        log["f"][k] = y.f
        log["f_grid"][k] = inp.f
        log["u_pos"][k] = y.u_pos
        log["id"][k] = y.id
        log["iq"][k] = y.iq
        log["id_ref"][k] = y.id_ref
        log["iq_ref"][k] = y.iq_ref
        log["frt"][k] = float(y.frt)
        m_next = (y.m_ab[0], y.m_ab[1])

        # Plant runs n_sub steps with the modulation computed one period earlier
        for _ in range(P.n_sub):
            vs_ab = grid_source(P, inp.u_abc, theta_src + inp.phi)
            plant.step(m_apply, vs_ab, inp.psrc)
            theta_src += two_pi_h * inp.f
        m_apply = m_next

    out = {name: np.asarray(values) for name, values in log.items()}
    out["t"] = np.arange(n) * P.Ts
    out["v_abc"] = np.asarray(v_abc)
    out["ig_abc"] = np.asarray(ig_abc)
    return out
