"""Run every experiment for the final report and save one CSV row per simulation.

  python scripts/run_experiments.py              # main sweep + lambda sensitivity
  python scripts/run_experiments.py --seeds 5    # fewer seeds (faster)
  python scripts/run_experiments.py --workers 4  # more parallel SUMO processes

Outputs: results/main_sweep.csv, results/lambda_sweep.csv (trip files in results/runs/).
"""
import argparse
import csv
import os
import sys
from multiprocessing import Pool

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import controller  # noqa: E402

ROOT = controller.ROOT
SCHEMES = ["FTC", "CFTC", "LAC", "NAC"]
DEMANDS = [0.10, 0.15, 0.20, 0.25, 0.30, 0.35, 0.40]
LAMBDAS = [0.0, 0.25, 0.50, 0.75, 1.00]
LAMBDA_PR = 0.30


def _job(args):
    scheme, pr, seed, lam = args
    return controller.run(scheme, pr, seed, os.path.join(ROOT, "results", "runs"), lam)


def run_all(jobs, path, workers):
    with Pool(workers) as pool:
        rows = []
        for i, r in enumerate(pool.imap_unordered(_job, jobs), 1):
            rows.append(r)
            print(f"[{i}/{len(jobs)}] {r['scheme']} pr={r['pr']:.2f} seed={r['seed']} "
                  f"lam={r['lam']:.2f} delay={r['delay']:.1f}s", flush=True)
    rows.sort(key=lambda r: (r["scheme"], r["pr"], r["lam"], r["seed"]))
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    print("saved", path)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--seeds", type=int, default=10)
    ap.add_argument("--workers", type=int, default=max(1, (os.cpu_count() or 2) - 1))
    ap.add_argument("--skip-lambda", action="store_true")
    a = ap.parse_args()
    os.makedirs(os.path.join(ROOT, "results"), exist_ok=True)
    seeds = range(1, a.seeds + 1)
    main = [(s, pr, sd, None) for s in SCHEMES for pr in DEMANDS for sd in seeds]
    run_all(main, os.path.join(ROOT, "results", "main_sweep.csv"), a.workers)
    if not a.skip_lambda:
        lam = [("NAC", LAMBDA_PR, sd, l) for l in LAMBDAS for sd in seeds]
        run_all(lam, os.path.join(ROOT, "results", "lambda_sweep.csv"), a.workers)
