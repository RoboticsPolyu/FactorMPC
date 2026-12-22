#!/usr/bin/env python3
"""Simulated obstacle-avoidance experiments of the FactorMPC paper (Fig. 5 and Fig. 6).

Runs the authors' simulator (IPN_MPC) without a window, with the factors of this repository, and
compares the boundary distance (centre distance - obstacle radius - vehicle radius) with the values
read from the paper's figures. Results go to $OUT_DIR, or to a new temporary directory.
"""
import argparse
import os
import re
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
IPN = Path(os.environ.get("IPN_DIR", "/opt/IPN_MPC"))
BIN = Path(os.environ.get("SIM_BIN_DIR", "/opt/sim_build"))
DT = 0.01
RADII = 0.10 + 0.20 / 2  # OBS1_RADIUS + UAV_SIZE / 2

# Smallest boundary distances [m] read from the paper's page image at 600 dpi
PAPER_FIG5 = {0.3: (0.0946, 0.1113), 1.2: (0.0495, 0.0662)}
PAPER_FIG6 = {0.0: -0.121, 0.3: 0.012, 1.3: 0.109}
PAPER_FIG6_APPROACHES = {
    0.0: (0.024, 0.327, -0.073, 0.212, -0.121, -0.085),
    0.3: (0.109, 0.406, 0.085, 0.297, 0.018, 0.012),
    1.3: (0.315, 0.612, 0.394, 0.539, 0.291, 0.109),
}


def set_keys(text, values):
    """Replace 'KEY : value' lines of the upstream YAML files."""
    for key, value in values.items():
        text, n = re.subn(rf"(?m)^{key}\s*:.*$", f"{key}: {value}", text)
        if n != 1:
            raise ValueError(f"{key}: {n} matches")
    return text


def simulate(out, name, graph, quad, factors="factormpc", y_offset=0.10, seed=None):
    """One closed-loop run; returns the simulator's log as an array."""
    run = out / name
    for sub in ("build", "config", "data/log"):
        (run / sub).mkdir(parents=True, exist_ok=True)
    for fname, values in (("factor_graph_TGyro_CBF.yaml", graph), ("quadrotor_TGyro_CBF.yaml", quad)):
        text = (IPN / "config" / fname).read_text()
        (run / "config" / fname).write_text(set_keys(text, values))
    env = dict(os.environ, REF_Y_OFFSET=str(y_offset))
    if seed is not None:
        env["MEAS_SEED"] = str(seed)
    with open(run / "stderr.txt", "w") as err:
        subprocess.run([str(BIN / f"cbf_sim_{factors}")], cwd=run / "build", env=env,
                       stdout=subprocess.DEVNULL, stderr=err, check=True)
    log = run / "data/log/JPC_TGyro_TGYRO_CBF_log.txt"
    data = np.loadtxt(log)
    shutil.move(str(log), str(out / f"{name}.txt"))
    shutil.rmtree(run)
    return data


def distance(data):
    return np.hypot(data[:, 0] - data[:, 33], data[:, 1] - data[:, 34]) - RADII


def moving(out, gamma, alpha=1.4, tag="", steps=2100, sigma=1, **kw):
    graph = dict(SIM_STEPS=steps, CBF_ALPHA=alpha, CBF_BETA=gamma, POINT_OBS_SIGMA=sigma)
    return simulate(out, f"fig6_gamma{gamma}{tag}", graph, dict(OBS_NUM=1, CYLINDER_NUM=0), **kw)


def static(out, alpha, tag="", steps=2100, sigma=1, y_offset=0.0, **kw):
    graph = dict(SIM_STEPS=steps, CBF_ALPHA=alpha, CBF_BETA=0, POINT_OBS_SIGMA=sigma)
    return simulate(out, f"fig5_alpha{alpha}{tag}", graph, dict(OBS_NUM=0, CYLINDER_NUM=1),
                    y_offset=y_offset, **kw)


def passes(d):
    """Smallest distance on the way out and on the way back of the first cycle (Fig. 5c: 2 to 5 s)."""
    return d[200:350].min(), d[350:500].min()


def approaches(d):
    """Smallest distance at each of the six closest approaches of Fig. 6b."""
    windows = ((0.8, 1.8), (5.2, 5.9), (7.6, 8.4), (11.8, 12.6), (15.7, 16.5), (18.7, 19.6))
    return [d[round(a / DT):round(b / DT)].min() for a, b in windows]


def solve_time(data):
    ms = 1e3 * data[:, 32]
    return f"solve time mean {ms.mean():.1f} ms, max {ms.max():.1f} ms"


def plot(out, fig5, fig6, authors):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, ax = plt.subplots(2, 2, figsize=(12, 7))
    for alpha, data in fig5.items():
        t = np.arange(len(data)) * DT
        ax[0, 0].plot(data[:, 0], data[:, 1], label=f"alpha {alpha}")
        ax[0, 1].plot(t, 100 * distance(data), label=f"alpha {alpha}")
    ax[0, 0].add_patch(plt.Circle((2, 0), 0.25, color="r", alpha=0.2))
    ax[0, 1].axhline(5, color="orange", ls=":")
    ax[0, 1].set(xlim=(2, 5), ylim=(0, 30), xlabel="time [s]", ylabel="distance [cm]", title="Fig. 5c")
    ax[0, 0].set(xlim=(-2.5, 3.5), ylim=(-1, 1), xlabel="x [m]", ylabel="y [m]", title="Fig. 5a")
    for gamma, data in fig6.items():
        t = np.arange(len(data)) * DT
        ax[1, 0].plot(data[:, 0], data[:, 1], label=f"gamma {gamma}")
        ax[1, 1].plot(t, distance(data), label=f"gamma {gamma}")
    ax[1, 1].plot(authors[:, 0], authors[:, 1], "k:", label="authors' curve, gamma 1.3")
    ax[1, 1].axhline(0.05, color="orange", ls=":")
    ax[1, 0].set(xlabel="x [m]", ylabel="y [m]", title="Fig. 6a")
    ax[1, 1].set(xlabel="time [s]", ylabel="distance [m]", title="Fig. 6b")
    for a in ax.flat:
        a.legend(fontsize=7)
        a.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(out / "fig5_fig6.png", dpi=110)


def main_experiment(out, factors):
    fig5 = {a: static(out, a, factors=factors) for a in PAPER_FIG5}
    fig6 = {g: moving(out, g, factors=factors) for g in PAPER_FIG6}
    checks = {}

    print("[fig5] static cylinder, distance-based CBF: smallest boundary distance [cm], out / back")
    ours5 = {}
    for alpha, data in fig5.items():
        ours5[alpha] = passes(distance(data))
        o, p = ours5[alpha], PAPER_FIG5[alpha]
        print(f"[fig5]   alpha {alpha}: {100*o[0]:6.2f} / {100*o[1]:6.2f}   paper {100*p[0]:5.2f} / "
              f"{100*p[1]:5.2f}   whole run {100*distance(data).min():6.2f}   {solve_time(data)}")
    checks["C1 alpha 0.3 keeps more distance than 1.2"] = all(a > b for a, b in zip(ours5[0.3], ours5[1.2]))
    checks["C2 minima within 3 cm of Fig. 5c"] = all(
        abs(o - p) <= 0.03 for a in PAPER_FIG5 for o, p in zip(ours5[a], PAPER_FIG5[a]))

    print("[fig6] cylinder on an ellipse at 2.4 m/s, 21 s: smallest boundary distance [m]")
    ours6 = {}
    for gamma, data in fig6.items():
        d = distance(data)
        ours6[gamma] = d.min()
        print(f"[fig6]   gamma {gamma}: {d.min():7.3f} at {DT*d.argmin():5.2f} s   paper {PAPER_FIG6[gamma]:7.3f}   "
              f"below 5 cm for {DT*(d < 0.05).sum():.2f} s   {solve_time(data)}")
        print("[fig6]     six approaches: ours  " + " ".join(f"{x:6.3f}" for x in approaches(d)))
        print("[fig6]                     paper " + " ".join(f"{x:6.3f}" for x in PAPER_FIG6_APPROACHES[gamma]))
    checks["C3 distance grows with gamma"] = ours6[0.0] < ours6[0.3] < ours6[1.3]
    checks["C4 gamma 1.3 above 5 cm, gamma 0 below 0"] = ours6[1.3] > 0.05 and ours6[0.0] < 0
    checks["C5 within 0.10 m of Fig. 6b"] = all(abs(ours6[g] - PAPER_FIG6[g]) <= 0.10 for g in PAPER_FIG6)

    authors = np.loadtxt(HERE / "authors_gamma1p3_distance.csv", delimiter=",")
    t = np.arange(700) * DT
    rms = np.sqrt(np.mean((distance(fig6[1.3])[:700] - np.interp(t, authors[:, 0], authors[:, 1])) ** 2))
    print(f"[fig6]   gamma 1.3, first 7 s: RMS difference from the authors' own curve {rms:.3f} m")
    checks["C6 authors' gamma 1.3 curve within 0.10 m RMS"] = rms <= 0.10

    plot(out, fig5, fig6, authors)
    for name, ok in checks.items():
        print(f"[check] {name}: {'yes' if ok else 'NO'}")
    return all(checks.values())


def extra_static(out, factors):
    """Not part of the verdict: Fig. 5 again with the reference offset the simulator ships (y = 0.10 m).

    The code multiplies dh/dt by CBF_ALPHA, the paper multiplies h by alpha, so both readings are run.
    """
    print("[extra] Fig. 5 with the shipped reference offset y = 0.10 m, smallest distance [cm], out / back")
    for label, value in (("CBF_ALPHA = alpha    ", lambda a: a), ("CBF_ALPHA = 1 / alpha", lambda a: 1 / a)):
        for alpha, paper in PAPER_FIG5.items():
            data = static(out, round(value(alpha), 4), tag="_y0.1", y_offset=0.10, factors=factors)
            o = passes(distance(data))
            print(f"[extra]   {label} alpha {alpha}: {100*o[0]:6.2f} / {100*o[1]:6.2f}   paper "
                  f"{100*paper[0]:5.2f} / {100*paper[1]:5.2f}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--factors", choices=("factormpc", "ipn"), default="factormpc",
                        help="factors of this repository, or the simulator's own copy")
    args = parser.parse_args()
    out = Path(os.environ.get("OUT_DIR") or tempfile.mkdtemp(prefix="factormpc_"))
    out.mkdir(parents=True, exist_ok=True)
    print(f"[demo] results in {out}", flush=True)
    subprocess.run([str(BIN / "check_jacobians")], check=True)
    ok = main_experiment(out, args.factors)
    extra_static(out, args.factors)
    print(f"[demo] RESULT: {'PASS' if ok else 'FAIL'}")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
