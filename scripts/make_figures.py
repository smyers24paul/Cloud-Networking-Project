"""Build the final-report figures and tables from results/*.csv.

  python scripts/make_figures.py

Outputs in figures/: fig2_delay.png ... fig6_lambda.png, summary_by_demand.csv,
table_results.tex (LaTeX table for Overleaf).
"""
import csv
import os
import statistics as st
from collections import defaultdict

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
RES, FIG = os.path.join(ROOT, "results"), os.path.join(ROOT, "figures")
SCHEMES = ["FTC", "CFTC", "LAC", "NAC"]
STYLE = {"FTC": ("#7F7F7F", "o", "--"), "CFTC": ("#E08214", "s", "--"),
         "LAC": ("#2CA58D", "^", "-"), "NAC": ("#1F5FBF", "D", "-")}
plt.rcParams.update({"font.family": "serif", "font.serif": ["Liberation Serif", "Times New Roman", "DejaVu Serif"],
                     "font.size": 8, "axes.labelsize": 8, "legend.fontsize": 7, "xtick.labelsize": 7.5,
                     "ytick.labelsize": 7.5, "axes.spines.top": False, "axes.spines.right": False,
                     "axes.linewidth": 0.6})


def load(name):
    with open(os.path.join(RES, name)) as f:
        rows = list(csv.DictReader(f))
    for r in rows:
        for k, v in r.items():
            if k != "scheme":
                r[k] = float(v)
    return rows


def agg(rows, key, by=("scheme", "pr")):
    groups = defaultdict(list)
    for r in rows:
        groups[tuple(r[b] for b in by)].append(r[key])
    return {g: (st.mean(v), st.stdev(v) if len(v) > 1 else 0.0, len(v)) for g, v in groups.items()}


def line_fig(rows, key, ylabel, fname, ylim0=True):
    a = agg(rows, key)
    prs = sorted({r["pr"] for r in rows})
    fig, ax = plt.subplots(figsize=(3.5, 2.4), dpi=300)
    for s in SCHEMES:
        c, m, ls = STYLE[s]
        mu = [a[(s, p)][0] for p in prs]
        sd = [a[(s, p)][1] for p in prs]
        ax.errorbar(prs, mu, yerr=sd, color=c, marker=m, ls=ls, lw=1.1, ms=3.5, capsize=2, elinewidth=0.6, label=s)
    ax.set_xlabel(r"Vehicle generation probability per route, $p_r$")
    ax.set_ylabel(ylabel)
    ax.set_xticks(prs)
    if ylim0:
        ax.set_ylim(bottom=0)
    ax.grid(axis="y", color="#E3E3E3", lw=0.5)
    ax.set_axisbelow(True)
    ax.legend(frameon=False, ncol=4, loc="upper left", handlelength=1.8, columnspacing=1.0)
    fig.tight_layout(pad=0.3)
    fig.savefig(os.path.join(FIG, fname))
    plt.close(fig)


def lambda_fig(rows):
    d, s = agg(rows, "delay", by=("lam",)), agg(rows, "stops", by=("lam",))
    lams = sorted(d)
    x = [l[0] for l in lams]
    fig, ax = plt.subplots(figsize=(3.5, 2.3), dpi=300)
    ax.errorbar(x, [d[l][0] for l in lams], yerr=[d[l][1] for l in lams], color="#1F5FBF", marker="D",
                lw=1.1, ms=3.5, capsize=2, elinewidth=0.6, label="Mean delay")
    ax.set_xlabel(r"Neighbor-report weight, $\lambda$")
    ax.set_ylabel("Mean vehicle delay (s/vehicle)")
    ax.set_xticks(x)
    ax2 = ax.twinx()
    ax2.spines["right"].set_visible(True)
    ax2.errorbar(x, [s[l][0] for l in lams], yerr=[s[l][1] for l in lams], color="#E08214", marker="s",
                 ls="--", lw=1.1, ms=3.5, capsize=2, elinewidth=0.6, label="Mean stops")
    ax2.set_ylabel("Mean stops per vehicle")
    h1, l1 = ax.get_legend_handles_labels()
    h2, l2 = ax2.get_legend_handles_labels()
    ax.legend(h1 + h2, l1 + l2, frameon=False, loc="upper center", ncol=2)
    ax.grid(axis="y", color="#E3E3E3", lw=0.5)
    fig.tight_layout(pad=0.3)
    fig.savefig(os.path.join(FIG, "fig6_lambda.png"))
    plt.close(fig)


def tables(rows):
    keys = ["delay", "waiting", "travel", "stops", "p95_delay", "queue", "throughput", "finish",
            "depart_delay", "vehicles", "teleports"]
    aggs = {k: agg(rows, k) for k in keys}
    prs = sorted({r["pr"] for r in rows})
    with open(os.path.join(FIG, "summary_by_demand.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["scheme", "pr", "runs"] + [f"{k}_{x}" for k in keys for x in ("mean", "sd")])
        for s in SCHEMES:
            for p in prs:
                w.writerow([s, p, aggs["delay"][(s, p)][2]] +
                           [f"{aggs[k][(s, p)][i]:.3f}" for k in keys for i in (0, 1)])
    # LaTeX table: all metrics at a representative demand + delay at every demand
    ref = 0.25
    names = [("delay", "Mean delay (s/veh)"), ("waiting", "Mean waiting time (s/veh)"),
             ("travel", "Mean travel time (s)"), ("stops", "Mean stops (per veh)"),
             ("p95_delay", "95th-pct delay (s)"), ("queue", "Mean queue (veh/approach)"),
             ("throughput", r"Completed by 200 s (veh)")]
    lines = [r"\begin{table}[t]", r"\centering",
             rf"\caption{{Performance Comparison at $p_r = {ref:.2f}$ (Mean of {aggs['delay'][('FTC', ref)][2]} Seeds)}}",
             r"\label{tab:results}", r"\begin{tabular}{lcccc}", r"\hline",
             r"Metric & FTC & CFTC & LAC & NAC \\", r"\hline"]
    for k, label in names:
        vals = [aggs[k][(s, ref)][0] for s in SCHEMES]
        fmt = "{:.2f}" if k == "stops" else "{:.1f}"
        lines.append(label + " & " + " & ".join(fmt.format(v) for v in vals) + r" \\")
    lines += [r"\hline", r"\end{tabular}", r"\end{table}"]
    with open(os.path.join(FIG, "table_results.tex"), "w") as f:
        f.write("\n".join(lines) + "\n")
    # console summary
    print(f"{'pr':>5} " + "".join(f"{s:>9}" for s in SCHEMES) + "   (mean delay, s)")
    for p in prs:
        print(f"{p:5.2f} " + "".join(f"{aggs['delay'][(s, p)][0]:9.1f}" for s in SCHEMES))
    print("teleports total:", sum(r["teleports"] for r in rows),
          " collisions total:", sum(r.get("collisions", 0) for r in rows))


if __name__ == "__main__":
    os.makedirs(FIG, exist_ok=True)
    rows = load("main_sweep.csv")
    line_fig(rows, "delay", "Mean vehicle delay (s/vehicle)", "fig2_delay.png")
    line_fig(rows, "queue", "Mean approach queue (vehicles)", "fig3_queue.png")
    line_fig(rows, "throughput", "Completed vehicles by t = 200 s", "fig4_throughput.png")
    line_fig(rows, "stops", "Mean stops per completed vehicle", "fig5_stops.png")
    tables(rows)
    if os.path.exists(os.path.join(RES, "lambda_sweep.csv")):
        lambda_fig(load("lambda_sweep.csv"))
    print("figures written to", FIG)
