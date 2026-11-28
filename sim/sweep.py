"""Run every design through a set of house-course scenarios (no video) and tabulate.

  python sweep.py                 # all designs x all scenarios, 3 at a time
  python sweep.py --designs tracker --scenarios baseline,code_max
Writes ../out/sweep_results.json and ../out/sweep_table.md
"""
import argparse, json, os, sys, time
from multiprocessing import Pool
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

SCENARIOS = {
    "baseline":    dict(desc="3 porch steps, 7 in risers / 11 in treads, curb cut, dry", course={}),
    "low_steps":   dict(desc="6 in risers / 12 in treads", course=dict(riser=0.15, tread=0.30)),
    "code_max":    dict(desc="7.75 in risers / 10 in treads (IRC limit)", course=dict(riser=0.197, tread=0.254)),
    "tall_old":    dict(desc="8.5 in risers / 10 in treads (older, out-of-code steps)", course=dict(riser=0.215, tread=0.254)),
    "no_curb_cut": dict(desc="no driveway apron: climb a 6 in curb from the street", course=dict(curb_cut=False)),
    "wet":         dict(desc="rain: friction 0.6 everywhere", course=dict(friction=0.6, grass_friction=0.4)),
    "heave_1.5in": dict(desc="1.5 in heaved slab lip on the walkway (clay soil)", course=dict(heave_lip=0.04)),
}


def _one(args):
    design, scen, seed = args
    import course as C
    C.Controller.STAIR_FLIP = float(os.environ.get("STAIR_FLIP", 0.0))
    t0 = time.time()
    try:
        res, _ = C.run(design, SCENARIOS[scen]["course"], {}, video=None, t_max=float(os.environ.get("TMAX", 110)), seed=seed)
    except Exception as e:  # keep the sweep going
        res = dict(design=design, success=False, failure=f"error: {e}")
    res["scenario"] = scen
    res["wall_s"] = round(time.time() - t0, 1)
    res["seed"] = seed
    print(f"{design:8s} {scen:12s} s{seed} -> {'OK ' if res.get('success') else 'FAIL'} {res.get('failure')} t={res.get('time_s')}s", flush=True)
    return res


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--designs", default="tracker,tristar,rocker")
    ap.add_argument("--scenarios", default=",".join(SCENARIOS))
    ap.add_argument("--procs", type=int, default=3)
    ap.add_argument("--seeds", type=int, default=0, help="0 = one nominal run per cell; N = N randomized runs per cell")
    ap.add_argument("--out", default=os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "out"))
    ap.add_argument("--tmax", type=float, default=110, help="sim seconds per mission (quadrupeds need ~160)")
    a = ap.parse_args()
    os.environ["TMAX"] = str(a.tmax)
    seeds = [None] if a.seeds == 0 else list(range(a.seeds))
    jobs = [(d, s, k) for s in a.scenarios.split(",") for d in a.designs.split(",") for k in seeds]
    with Pool(a.procs) as pool:
        results = pool.map(_one, jobs, chunksize=1)
    os.makedirs(a.out, exist_ok=True)
    with open(os.path.join(a.out, "sweep_results.json"), "w") as f:
        json.dump(results, f, indent=1)
    designs = a.designs.split(",")
    lines = ["| Scenario | " + " | ".join(designs) + " |", "|---|" + "---|" * len(designs)]
    for s in a.scenarios.split(","):
        row = [f"{s}: {SCENARIOS[s]['desc']}"]
        for d in designs:
            rs = [x for x in results if x["design"] == d and x["scenario"] == s]
            ok = [x for x in rs if x.get("success")]
            if len(rs) == 1:
                r = rs[0]
                row.append(f"✅ {r['time_s']} s, peak {r['parcel_peak_g']} g" if ok else f"❌ {r.get('failure') or 'parcel not on porch'}")
            else:
                fails = sorted({x.get("failure") or "parcel not on porch" for x in rs if not x.get("success")})
                t = f", median {sorted(x['time_s'] for x in ok)[len(ok)//2]} s" if ok else ""
                row.append(f"{len(ok)}/{len(rs)}{t}" + (f" (fails: {', '.join(fails)})" if fails else ""))
        lines.append("| " + " | ".join(row) + " |")
    open(os.path.join(a.out, "sweep_table.md"), "w").write("\n".join(lines) + "\n")
    print("\n".join(lines))
