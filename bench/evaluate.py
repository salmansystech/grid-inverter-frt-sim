"""Metrics and pass/fail checks: port of src/analysis/evaluate_scenario.m.

Metric definitions are documented in docs/TEST_PLAN.md.
"""
import math
from dataclasses import dataclass
from typing import Dict, List, Tuple

import numpy as np

from .plant import PlantParams
from .scenarios import Scenario


@dataclass
class Check:
    metric: str
    op: str
    limit: float
    value: float
    passed: bool


def _window(t, a, b):
    return (t >= a) & (t < b)


def _first_time(t, cond, t0):
    """Time from t0 until cond is first true; inf if it never happens."""
    idx = np.flatnonzero(cond)
    return math.inf if idx.size == 0 else float(t[idx[0]] - t0)


def _settle_time(t, outside, t0):
    """Time from t0 until the signal last leaves its tolerance band; inf if
    it is still outside at the end of the run."""
    idx = np.flatnonzero(outside & (t >= t0))
    if idx.size == 0:
        return 0.0
    k = idx[-1]
    return math.inf if k == t.size - 1 else float(t[k + 1] - t0)


def compute_metrics(log: Dict[str, np.ndarray], sc: Scenario, P: PlantParams) -> Dict[str, float]:
    t = log["t"]
    sn = P.Sn
    ig = np.max(np.abs(log["ig_abc"]), axis=1) / P.Ipk   # worst-phase grid current [pu]
    on = t >= sc.t_enable
    events = [e for e in (sc.t_fault, sc.t_clear, sc.t_jump, sc.t_fstep, sc.t_Q) if math.isfinite(e)]
    m = {}

    # Limits that apply to every scenario
    m["i_peak_pu"] = float(ig[on].max())
    quiet = on.copy()
    for te in events:
        quiet &= ~((t >= te) & (t < te + 0.01))
    m["i_sustained_pu"] = float(ig[quiet].max())
    m["vdc_max_pu"] = float(log["vdc"][on].max() / P.Vdc_ref)
    m["vdc_min_pu"] = float(log["vdc"][on].min() / P.Vdc_ref)

    # Steady state before the first event and at the end
    t_pre = min(events + [sc.Tend])
    w = _window(t, t_pre - 0.05, t_pre)
    m["p_err_pre"] = float(abs(log["P"][w].mean() - sc.P_set) / sn)
    m["vdc_err_pre"] = float(abs(log["vdc"][w].mean() - P.Vdc_ref) / P.Vdc_ref)

    w = _window(t, sc.Tend - 0.05, sc.Tend)
    q_final = sc.Q_set if sc.t_Q < sc.Tend else 0.0
    m["p_err_final"] = float(abs(log["P"][w].mean() - sc.P_set) / sn)
    m["q_err_final"] = float(abs(log["Q"][w].mean() - q_final) / sn)
    # MATLAB's std normalises by N - 1
    m["p_osc"] = float(log["P"][_window(t, sc.Tend - 0.1, sc.Tend)].std(ddof=1) / sn)

    # Reactive power step
    m["q_settle"] = math.nan
    if math.isfinite(sc.t_Q):
        m["q_settle"] = _settle_time(t, np.abs(log["Q"] - sc.Q_set) / sn > 0.05, sc.t_Q)

    # Fault ride-through
    for name in ("iq_rise", "iq_track_err", "iq_inject", "p_recovery"):
        m[name] = math.nan
    if math.isfinite(sc.t_fault):
        w = _window(t, sc.t_fault + 0.04, sc.t_clear)
        iq_target = log["iq_ref"][w].mean()
        m["iq_inject"] = float(-log["iq"][w].mean())
        m["iq_track_err"] = float(abs((log["iq"][w] - log["iq_ref"][w]).mean()))
        m["iq_rise"] = _first_time(t, (t >= sc.t_fault) & (log["iq"] <= 0.9 * iq_target), sc.t_fault)
        m["p_recovery"] = _first_time(t, (t >= sc.t_clear) & (log["P"] >= 0.9 * sc.P_set), sc.t_clear)

    # PLL: phase jump and frequency step
    m["pll_settle"] = math.nan
    if math.isfinite(sc.t_jump):
        err = np.degrees(np.angle(np.exp(1j * (log["theta"] - log["theta_g"]))))
        # The PLL locks to the PCC, a few degrees from the source angle
        # because of the grid impedance; compare against that offset.
        offset = err[_window(t, sc.t_jump - 0.05, sc.t_jump)].mean()
        m["pll_settle"] = _settle_time(t, np.abs(err - offset) > 2, sc.t_jump)
    m["f_settle"] = math.nan
    m["f_err_final"] = math.nan
    if math.isfinite(sc.t_fstep):
        m["f_settle"] = _settle_time(t, np.abs(log["f"] - log["f_grid"]) > 0.05, sc.t_fstep)
        m["f_err_final"] = float(abs(log["f"][_window(t, sc.Tend - 0.05, sc.Tend)].mean() - sc.f_step))
    return m


def evaluate(log, sc: Scenario, P: PlantParams) -> Tuple[List[Check], Dict[str, float]]:
    """Metrics and one Check per criterion of the scenario."""
    m = compute_metrics(log, sc, P)
    checks = []
    for name, op, limit in sc.criteria:
        if name not in m:
            raise KeyError(f'Scenario "{sc.name}" checks unknown metric "{name}". '
                           f"Known metrics: {', '.join(m)}")
        value = m[name]
        if op == "<=":
            passed = value <= limit
        elif op == ">=":
            passed = value >= limit
        else:
            raise ValueError(f'Unknown operator "{op}"')
        checks.append(Check(name, op, limit, value, bool(passed)))
    return checks, m
