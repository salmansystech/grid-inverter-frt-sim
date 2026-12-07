"""The test matrix: port of tests/make_scenario.m and tests/scenarios.m.

Keep the two in step: a scenario or limit changed in one must change in
the other (see docs/DEVELOPER_GUIDE.md).
"""
import math
from dataclasses import dataclass, field
from typing import List, Tuple

INF = math.inf

Criterion = Tuple[str, str, float]   # (metric, '<=' or '>=', limit)


@dataclass(frozen=True)
class Scenario:
    """Defaults: enable at 0.1 s, DC source ramps to 10 kW from 0.15 s to
    0.25 s, healthy stiff grid (SCR 20), no events."""
    name: str
    description: str = ""
    Tend: float = 0.6
    SCR: float = 20.0
    t_enable: float = 0.1
    P_set: float = 10e3       # [W]
    t_P: float = 0.15         # [s]
    P_ramp: float = 100e3     # [W/s]
    Q_set: float = 0.0        # [var]
    t_Q: float = INF
    t_fault: float = INF      # fault applied at the grid source
    t_clear: float = INF
    u_fault: Tuple[float, float, float] = (1.0, 1.0, 1.0)
    t_jump: float = INF
    jump_deg: float = 0.0
    t_fstep: float = INF
    f_step: float = 50.0
    criteria: List[Criterion] = field(default_factory=list)


@dataclass
class Inputs:
    psrc: float      # DC source power [W]
    q: float         # reactive power command [var]
    enable: bool     # converter enable
    u_abc: Tuple[float, float, float]   # per-phase grid source magnitude [pu]
    phi: float       # source phase offset [rad]
    f: float         # source frequency [Hz]


def scenario_inputs(sc: Scenario, t: float) -> Inputs:
    """Time-varying stimuli of a scenario at time t (src/sim/scenario_inputs.m)."""
    return Inputs(
        psrc=min(max(t - sc.t_P, 0.0) * sc.P_ramp, sc.P_set),
        q=sc.Q_set if t >= sc.t_Q else 0.0,
        enable=t >= sc.t_enable,
        u_abc=sc.u_fault if sc.t_fault <= t < sc.t_clear else (1.0, 1.0, 1.0),
        phi=math.radians(sc.jump_deg) if t >= sc.t_jump else 0.0,
        f=sc.f_step if t >= sc.t_fstep else 50.0,
    )


# Checked in every scenario
BASE = [("i_sustained_pu", "<=", 1.20),
        ("vdc_max_pu", "<=", 1.15),
        ("vdc_min_pu", ">=", 0.90),
        ("p_err_final", "<=", 0.02)]

# Added for fault ride-through scenarios
FRT = [("i_peak_pu", "<=", 2.00),
       ("iq_rise", "<=", 0.03),
       ("iq_track_err", "<=", 0.05),
       ("p_recovery", "<=", 0.10)]

FAULT = dict(Tend=1.0, t_fault=0.45, t_clear=0.60)


def _relax(criteria: List[Criterion], **limits) -> List[Criterion]:
    return [(m, op, limits.get(m, lim)) for m, op, lim in criteria]


def scenarios() -> List[Scenario]:
    return [
        Scenario("steady_state", "Start-up and 10 kW export on a stiff grid",
                 criteria=BASE + [("p_err_pre", "<=", 0.02), ("vdc_err_pre", "<=", 0.01),
                                  ("p_osc", "<=", 0.01), ("q_err_final", "<=", 0.02)]),
        Scenario("q_step", "5 kvar reactive power step at full active power",
                 Tend=0.7, Q_set=5e3, t_Q=0.45,
                 criteria=BASE + [("q_settle", "<=", 0.02), ("q_err_final", "<=", 0.03)]),
        Scenario("sym_dip_50", "Three-phase dip to 50 % for 150 ms", **FAULT,
                 u_fault=(0.5, 0.5, 0.5), criteria=BASE + FRT),
        Scenario("sym_dip_20", "Three-phase dip to 20 % for 150 ms", **FAULT,
                 u_fault=(0.2, 0.2, 0.2), criteria=BASE + FRT),
        Scenario("sym_dip_05", "Near-zero voltage ride-through, 5 % for 150 ms", **FAULT,
                 u_fault=(0.05, 0.05, 0.05), criteria=BASE + FRT),
        Scenario("asym_1ph_20", "Single-phase dip, phase a to 20 % for 150 ms", **FAULT,
                 u_fault=(0.2, 1.0, 1.0), criteria=BASE + FRT),
        Scenario("asym_2ph_50", "Two-phase dip, phases b and c to 50 % for 150 ms", **FAULT,
                 u_fault=(1.0, 0.5, 0.5), criteria=BASE + FRT),
        Scenario("phase_jump_20", "20 degree phase jump of the grid voltage",
                 Tend=0.8, t_jump=0.45, jump_deg=20,
                 criteria=BASE + [("pll_settle", "<=", 0.10)]),
        Scenario("freq_step", "Grid frequency step 50 Hz -> 49.5 Hz",
                 Tend=0.9, t_fstep=0.45, f_step=49.5,
                 criteria=BASE + [("f_settle", "<=", 0.15), ("f_err_final", "<=", 0.01)]),
        Scenario("weak_scr3", "Full power export into a weak grid (SCR 3)", SCR=3,
                 criteria=BASE + [("p_err_pre", "<=", 0.02), ("p_osc", "<=", 0.01)]),
        # Weak grid: slower reactive current build-up and more post-fault
        # overshoot are expected, so two limits are relaxed.
        Scenario("weak_scr3_dip50", "Three-phase dip to 50 % on a weak grid (SCR 3)", **FAULT,
                 SCR=3, u_fault=(0.5, 0.5, 0.5),
                 criteria=_relax(BASE + FRT, i_sustained_pu=1.25, iq_rise=0.05)),
    ]


def select(names=None) -> List[Scenario]:
    """All scenarios, or the named ones; unknown names raise ValueError."""
    all_scenarios = scenarios()
    if not names:
        return all_scenarios
    known = {sc.name for sc in all_scenarios}
    unknown = [n for n in names if n not in known]
    if unknown:
        raise ValueError(f"Unknown scenario(s): {', '.join(unknown)}. "
                         f"Available: {', '.join(sc.name for sc in all_scenarios)}")
    return [sc for sc in all_scenarios if sc.name in names]
