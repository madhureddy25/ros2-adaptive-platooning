#!/usr/bin/env python3
"""
train_marl.py  --  offline trainer for the Strategy-5 MARL policy (Option B).

The policy is a small lookup table:  info-age band -> time-gap h  (bands: good/degraded/poor).
Both followers SHARE this policy (parameter sharing => minimal multi-agent RL). We LEARN the
table by policy search (coordinate descent) over the PyChrono twin: for each band we try a grid
of h values, evaluate a cost averaged over several random seeds, and keep the best -- repeating
for a couple of passes. The result is saved to marl_policy.json, which chrono_multistrategy.py
loads automatically for '--strategy marl'.

HONESTY: this is policy-search RL over a discrete comms-state policy, not deep RL. It is
reproducible and safe (the deterministic CACC still computes acceleration; the policy only sets h).

Run from project root, in chrono_env (this is COMPUTE-HEAVY -- each evaluation is a full run):
    python train_marl.py                      # defaults: 3 seeds, grid, ~2 passes
    python train_marl.py --seeds 2 --passes 1 # faster / rougher
"""
import sys, os, json, argparse, traceback

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.getcwd())

try:
    import chrono_multistrategy as ms
except Exception:
    print("[FAIL] import chrono_multistrategy (run from project root, in chrono_env)")
    print(traceback.format_exc()); sys.exit(1)

# cost weights: minimise spacing error; keep a safety margin; penalise control effort a little
SAFE_MIN = 8.0            # min gap (m) we want to stay above (vehicle length is 4.6)
W_SAFE   = 2.0
W_EFFORT = 0.10
BIG      = 1e6            # collision penalty

H_GRID = [0.5, 0.6, 0.7, 0.8, 0.9, 1.0, 1.1, 1.2]


def cost_of(policy, seeds, delay, loss, rate, outdir):
    """Mean cost of a candidate policy over seeds (lower is better)."""
    ms.MARL_POLICY_OVERRIDE = policy
    tot = 0.0
    for sd in seeds:
        r = ms.run_new("marl", delay, loss, rate, sd, outdir, write_csv=False)
        if r["collision"]:
            tot += BIG; continue
        J = r["rms_ge3"] + W_SAFE*max(0.0, SAFE_MIN - r["min_gap23"]) + W_EFFORT*r["rms_ades3"]
        tot += J
    ms.MARL_POLICY_OVERRIDE = None
    return tot/len(seeds)


def cost_multi(policy, seeds, outdir):
    """#4 multi-condition training: average cost over ALL CHRONO-7 conditions so the learned policy
    generalises (fixes the single-condition overfitting the Monte-Carlo exposed)."""
    tot = 0.0; n = 0
    for (name, d, l, r) in ms.CHRONO7_CASES:
        tot += cost_of(policy, seeds, d, l, r, outdir); n += 1
    return tot / n


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seeds", type=int, default=3)
    ap.add_argument("--multi", action="store_true", help="train across ALL conditions (generalising policy)")
    ap.add_argument("--passes", type=int, default=2)
    ap.add_argument("--delay", type=float, default=ms.c6.DEF_DELAY*1000, help="ms")
    ap.add_argument("--loss",  type=float, default=ms.c6.DEF_LOSS*100,  help="%%")
    ap.add_argument("--rate",  type=float, default=ms.c6.DEF_RATE,      help="Hz")
    args = ap.parse_args()
    outdir = os.path.dirname(os.path.abspath(__file__))
    delay, loss, rate = args.delay/1000.0, args.loss/100.0, args.rate
    seeds = list(range(201, 201+args.seeds))     # train seeds (distinct from eval seeds 101..)

    print("="*90)
    print("  TRAIN MARL POLICY  (band -> time-gap h)   policy-search over the PyChrono twin")
    print("="*90)
    print(f"  seeds {seeds}  passes {args.passes}  link {delay*1000:.0f}ms/{rate:.0f}Hz/{loss*100:.0f}%")
    print("  (compute-heavy: each candidate is a full run per seed)\n")

    policy = dict(ms.sx.HEURISTIC_POLICY)        # start from the heuristic
    best = (cost_multi(policy, seeds, outdir) if args.multi else cost_of(policy, seeds, delay, loss, rate, outdir))
    print(f"  start heuristic {policy}  cost {best:.4f}")

    bands = ["good", "degraded", "poor"]
    for p in range(args.passes):
        for b in bands:
            b_best_h, b_best_cost = policy[b], best
            for hv in H_GRID:
                if hv == policy[b]:
                    continue
                cand = dict(policy); cand[b] = hv
                c = (cost_multi(cand, seeds, outdir) if args.multi else cost_of(cand, seeds, delay, loss, rate, outdir))
                tag = " *" if c < b_best_cost else ""
                print(f"   pass {p+1} band {b:9s} h={hv:.1f} -> cost {c:.4f}{tag}")
                if c < b_best_cost:
                    b_best_cost, b_best_h = c, hv
            policy[b] = b_best_h; best = b_best_cost
            print(f"  -> band {b}: h={b_best_h:.1f}  (best cost {best:.4f})   policy now {policy}")

    path = os.path.join(outdir, ms.MARL_POLICY_FILE)
    with open(path, "w") as fh:
        json.dump(policy, fh, indent=2)
    print("\n"+"="*90)
    print(f"  TRAINED POLICY: {policy}")
    print(f"  saved -> {os.path.basename(path)}")
    print(f"  now run:  python chrono_multistrategy.py --strategy marl --seeds 8")
    print("="*90)
    return 0


if __name__ == "__main__":
    try: sys.exit(main())
    except Exception:
        print("[FAIL] runtime"); print(traceback.format_exc()); sys.exit(1)