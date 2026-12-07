"""Closed-loop acceptance tests of the C controller (run: python -m pytest bench).

Needs the shared libraries from the firmware build (see firmware/README.md).
"""
import math
from dataclasses import replace

import pytest

from bench.__main__ import PRECISION_TOLERANCE_PU, max_deviation
from bench.controller import CController
from bench.evaluate import evaluate
from bench.plant import PlantParams
from bench.scenarios import scenarios, select
from bench.simulate import run_simulation

P = PlantParams()


@pytest.fixture(scope="module")
def ctrl():
    return CController("float")


@pytest.fixture(scope="module")
def ctrl_double():
    return CController("double")


def test_controller_and_plant_use_the_same_ratings(ctrl):
    """The C gains are derived from the same plant the bench simulates."""
    c = ctrl.params
    assert c.Ts == pytest.approx(P.Ts)
    assert c.wn == pytest.approx(P.wn)
    assert c.Vpk == pytest.approx(P.Vpk, rel=1e-6)
    assert c.Ipk == pytest.approx(P.Ipk, rel=1e-6)
    assert c.L1 == pytest.approx(P.L1)
    assert c.Vdc_ref == pytest.approx(P.Vdc_ref)


@pytest.mark.parametrize("sc", scenarios(), ids=lambda sc: sc.name)
def test_scenario_passes(ctrl, sc):
    checks, _ = evaluate(run_simulation(sc, ctrl, P), sc, P)
    failed = [f"{c.metric} = {c.value:.4g} (limit {c.op} {c.limit:g})" for c in checks if not c.passed]
    assert not failed, f"{sc.name}: " + "; ".join(failed)


@pytest.mark.parametrize("name", ["sym_dip_20", "asym_1ph_20", "weak_scr3_dip50"])
def test_float_build_matches_double_build(ctrl, ctrl_double, name):
    sc = select([name])[0]
    deviation = max_deviation(run_simulation(sc, ctrl, P), run_simulation(sc, ctrl_double, P), P)
    assert deviation <= PRECISION_TOLERANCE_PU


def test_bench_detects_a_broken_controller(ctrl):
    """A test bench that cannot fail proves nothing: detune the current loop
    and check that the fault scenario fails."""
    sc = select(["sym_dip_50"])[0]
    original = ctrl.params.kp_i
    try:
        ctrl.params.kp_i = original / 20
        checks, _ = evaluate(run_simulation(sc, ctrl, P), sc, P)
    finally:
        ctrl.params.kp_i = original
    assert not all(c.passed for c in checks)


def test_unknown_scenario_is_rejected():
    with pytest.raises(ValueError, match="Unknown scenario"):
        select(["sym_dip_99"])


def test_unknown_metric_is_rejected(ctrl):
    sc = replace(select(["steady_state"])[0], Tend=0.3, criteria=[("i_sustaned_pu", "<=", 1.2)])
    with pytest.raises(KeyError, match="unknown metric"):
        evaluate(run_simulation(sc, ctrl, P), sc, P)


def test_metrics_that_do_not_apply_are_nan(ctrl):
    sc = replace(select(["steady_state"])[0], Tend=0.3)
    _, m = evaluate(run_simulation(sc, ctrl, P), sc, P)
    assert math.isnan(m["iq_rise"]) and math.isnan(m["pll_settle"]) and math.isnan(m["q_settle"])
