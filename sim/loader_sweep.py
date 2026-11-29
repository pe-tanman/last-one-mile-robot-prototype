"""Monte Carlo test of the van loading system: N seeds x 6 random parcels per scenario.

  python loader_sweep.py --seeds 20 --procs 4      # writes ../out/loader_results.json and ../out/loader_table.md
"""
import argparse, json, os, sys, statistics as st
from multiprocessing import Pool
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

SCENARIOS = {
    "baseline": dict(desc="flat street, parcels 0.3 to 7 kg, 400 N suction", kw={}),
    "hill": dict(desc="van parked on an 8% grade with a 3% road crown", kw=dict(grade=0.08, crown=0.03)),
    "heavy": dict(desc="parcels up to 12 kg (beyond the 7 kg spec)", kw=dict(max_mass=12.0)),
    "weak_suction": dict(desc="150 N suction (worn pad or porous box)", kw=dict(suction=150.0)),
    "fast": dict(desc="gantry at 2x speed and acceleration", kw=dict(speed=2.0)),
    "noisy_vision": dict(desc="parcel pose estimate off by 2 cm / 4 deg (1 sigma)", kw=dict(noise_xy=0.02, noise_yaw=0.07)),
    "lopsided": dict(desc="60% of each parcel's mass in one end", kw=dict(lopsided=True)),
    "weak_heavy": dict(desc="120 N suction with parcels up to 12 kg", kw=dict(suction=120.0, max_mass=12.0)),
    "fast4x": dict(desc="gantry at 4x speed and acceleration", kw=dict(speed=4.0)),
    "worst": dict(desc="hill + noisy vision + lopsided + 2x speed", kw=dict(grade=0.08, crown=0.03, noise_xy=0.02, noise_yaw=0.07, lopsided=True, speed=2.0)),
    "noisy_vision_off": dict(desc="noisy vision, second look OFF", kw=dict(noise_xy=0.02, noise_yaw=0.07, recheck=False)),
    "weak_heavy_off": dict(desc="120 N suction, up to 12 kg, weigh check OFF", kw=dict(suction=120.0, max_mass=12.0, weigh=False)),
    "worst_off": dict(desc="worst case with both safeguards OFF", kw=dict(grade=0.08, crown=0.03, noise_xy=0.02, noise_yaw=0.07, lopsided=True, speed=2.0, recheck=False, weigh=False)),
    "tracker": dict(desc="tracked robot (design A) docked instead of the large quadruped", kw=dict(design="tracker")),
}


def _one(args):
    scen, seed = args
    import loader
    kw = dict(SCENARIOS[scen]["kw"])
    design = kw.pop("design", "quad_l")
    try:
        r = loader.Loader(design, seed, 6, **kw).run()
    except Exception as e:
        r = dict(error=str(e), cycles=[], deploy={})
    r.update(scenario=scen, seed=seed)
    print(f"{scen:13s} s{seed:<3d} loaded {sum(c['ok'] for c in r['cycles'])}/{len(r['cycles'])} deploy_ok={r.get('deploy', {}).get('parcel_in_tray')}", flush=True)
    return r


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--seeds", type=int, default=20)
    ap.add_argument("--procs", type=int, default=4)
    ap.add_argument("--scenarios", default=",".join(SCENARIOS))
    ap.add_argument("--out", default=os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "out"))
    a = ap.parse_args()
    jobs = [(s, k) for s in a.scenarios.split(",") for k in range(a.seeds)]
    with Pool(a.procs) as p:
        res = p.map(_one, jobs, chunksize=1)
    json.dump(res, open(os.path.join(a.out, "loader_results.json"), "w"), indent=1)
    rows = ["| Scenario | Loads placed | Drops in transit | Refused (safe) | Median cycle | Parcel peak g (median / max) | Max placement error | Deploys with parcel kept | Max robot tilt in deploy |",
            "|---|---|---|---|---|---|---|---|---|"]
    for s in a.scenarios.split(","):
        rs = [r for r in res if r["scenario"] == s]
        cyc = [c for r in rs for c in r["cycles"]]
        ok = [c for c in cyc if c["ok"]]
        dr = sum(c["dropped"] for c in cyc)
        err = max((max(abs(c["off_x"]), abs(c["off_y"])) for c in ok), default=0)
        dep = [r["deploy"] for r in rs if r.get("deploy")]
        rej = sum(c.get("rejected", False) for c in cyc)
        rows.append(f"| {s}: {SCENARIOS[s]['desc']} | {len(ok)}/{len(cyc)} | {dr} | {rej} | "
                    f"{st.median(c['cycle_s'] for c in cyc):.1f} s | "
                    f"{st.median(c['peak_g'] for c in cyc):.2f} / {max(c['peak_g'] for c in cyc):.2f} | "
                    f"{err*100:.1f} cm | {sum(bool(d.get('parcel_in_tray')) for d in dep)}/{len(dep)} | "
                    f"{max(d.get('max_robot_tilt_deg', 0) for d in dep):.1f} deg |")
    open(os.path.join(a.out, "loader_table.md"), "w").write("\n".join(rows) + "\n")
    print("\n".join(rows))
