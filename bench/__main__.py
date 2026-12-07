"""Run the test matrix against the compiled C controller.

    python -m bench                          all scenarios, float build
    python -m bench --only sym_dip_20 q_step
    python -m bench --precision double
    python -m bench --compare-precision      also run the double build and
                                             report the float/double deviation
    python -m bench --plots                  save one PNG per scenario

Writes results/bench/report.md and exits with status 1 if any check fails,
so CI marks the run red.
"""
import argparse
import sys
import time
from datetime import datetime
from pathlib import Path

import numpy as np

from .controller import REPO_ROOT, CController
from .evaluate import evaluate
from .plant import PlantParams
from .scenarios import select
from .simulate import run_simulation

# Float and double builds may differ in rounding only: above this the float
# build is not a faithful implementation of the design
PRECISION_TOLERANCE_PU = 0.01


def max_deviation(a, b, P: PlantParams) -> float:
    """Largest difference between two runs, in pu: grid current, DC voltage, iq."""
    return float(max(np.max(np.abs(a["ig_abc"] - b["ig_abc"])) / P.Ipk,
                     np.max(np.abs(a["vdc"] - b["vdc"])) / P.Vdc_ref,
                     np.max(np.abs(a["iq"] - b["iq"]))))


def plot(log, sc, P: PlantParams, path: Path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    t = log["t"] * 1e3
    fig, axes = plt.subplots(3, 2, figsize=(11, 9), sharex=True)
    ax = axes.ravel()
    ax[0].plot(t, log["v_abc"] / P.Vpk)
    ax[0].set(ylabel="PCC voltage [pu]", title="PCC phase voltages")
    ax[1].plot(t, log["ig_abc"] / P.Ipk)
    ax[1].set(ylabel="Grid current [pu]", title="Grid phase currents")
    ax[2].plot(t, log["id"], "b", t, log["id_ref"], "b--", t, log["iq"], "r", t, log["iq_ref"], "r--")
    ax[2].set(ylabel="Current [pu]", title="dq currents (dashed: reference)")
    ax[3].plot(t, log["P"] / P.Sn, t, log["Q"] / P.Sn, t, log["u_pos"])
    ax[3].set(ylabel="[pu]", title="Power at PCC and positive-sequence voltage")
    ax[3].legend(["P", "Q", "|v+|"])
    ax[4].plot(t, log["vdc"] / P.Vdc_ref, label="Vdc [pu]")
    ax[4].plot(t, log["chop"], label="chopper duty")
    ax[4].set(xlabel="Time [ms]", title="DC link")
    ax[4].legend()
    ax[5].plot(t, log["f"], t, log["f_grid"], "--", t, 50 + log["frt"], ":")
    ax[5].set(xlabel="Time [ms]", ylabel="[Hz]", title="PLL frequency (dotted: FRT active, offset +1)")
    for a in ax:
        a.grid(True)
    ax[0].set_xlim(sc.t_enable * 1e3, sc.Tend * 1e3)
    fig.suptitle(f"{sc.name}: {sc.description} (C controller, {log['precision']})")
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


def write_report(results, precision: str, path: Path):
    n_pass = sum(r["passed"] for r in results)
    lines = ["# C controller test bench report", "",
             f"Generated {datetime.now():%Y-%m-%d %H:%M} with the {precision}-precision C "
             f"controller. **{n_pass} of {len(results)} scenarios passed.**", "",
             "| Scenario | Description | Result | Run time |", "|---|---|---|---|"]
    for r in results:
        lines.append(f"| [{r['name']}](#{r['name']}) | {r['description']} | "
                     f"{'PASS' if r['passed'] else '**FAIL**'} | {r['seconds']:.1f} s |")

    if any("deviation" in r for r in results):
        lines += ["", "## Float vs double", "",
                  "Largest difference between the float and double builds over the whole run "
                  "(grid current, DC voltage and i_q, in pu). "
                  f"Limit: {PRECISION_TOLERANCE_PU} pu.", "",
                  "| Scenario | Max deviation [pu] | Result |", "|---|---|---|"]
        for r in results:
            ok = r["deviation"] <= PRECISION_TOLERANCE_PU
            lines.append(f"| {r['name']} | {r['deviation']:.2e} | {'PASS' if ok else '**FAIL**'} |")

    for r in results:
        lines += ["", f'<a id="{r["name"]}"></a>', f"## {r['name']}", "", r["description"], "",
                  "| Metric | Limit | Value | Result |", "|---|---|---|---|"]
        for c in r["checks"]:
            lines.append(f"| `{c.metric}` | {c.op} {c.limit:g} | {c.value:.4g} | "
                         f"{'PASS' if c.passed else '**FAIL**'} |")
        if r.get("plot"):
            lines += ["", f"![{r['name']}]({r['plot']})"]
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(prog="python -m bench", description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--only", nargs="+", metavar="NAME", help="scenarios to run")
    parser.add_argument("--precision", choices=("float", "double"), default="float")
    parser.add_argument("--compare-precision", action="store_true",
                        help="also run the other precision and check the deviation")
    parser.add_argument("--plots", action="store_true", help="save one PNG per scenario")
    parser.add_argument("--out", type=Path, default=REPO_ROOT / "results" / "bench")
    args = parser.parse_args(argv)

    try:
        selected = select(args.only)
    except ValueError as e:
        parser.error(str(e))

    P = PlantParams()
    ctrl = CController(args.precision)
    other = None
    if args.compare_precision:
        other = CController("double" if args.precision == "float" else "float")
    args.out.mkdir(parents=True, exist_ok=True)

    results = []
    for sc in selected:
        print(f"{sc.name:<18} ", end="", flush=True)
        start = time.perf_counter()
        log = run_simulation(sc, ctrl, P)
        log["precision"] = args.precision
        checks, metrics = evaluate(log, sc, P)
        result = {"name": sc.name, "description": sc.description, "checks": checks,
                  "metrics": metrics, "passed": all(c.passed for c in checks)}
        if other is not None:
            result["deviation"] = max_deviation(log, run_simulation(sc, other, P), P)
            result["passed"] = result["passed"] and result["deviation"] <= PRECISION_TOLERANCE_PU
        if args.plots:
            result["plot"] = f"{sc.name}.png"
            plot(log, sc, P, args.out / result["plot"])
        result["seconds"] = time.perf_counter() - start
        results.append(result)

        failed = [c.metric for c in checks if not c.passed]
        if "deviation" in result and result["deviation"] > PRECISION_TOLERANCE_PU:
            failed.append("float/double deviation")
        status = "PASS" if result["passed"] else f"FAIL: {', '.join(failed)}"
        extra = f", float/double {result['deviation']:.1e} pu" if "deviation" in result else ""
        print(f"{status}  ({result['seconds']:.1f} s{extra})")

    report = args.out / "report.md"
    write_report(results, args.precision, report)
    n_pass = sum(r["passed"] for r in results)
    print(f"\n{n_pass}/{len(results)} scenarios passed. Report: {report}")
    return 0 if n_pass == len(results) else 1


if __name__ == "__main__":
    sys.exit(main())
