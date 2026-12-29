"""Builds the frame-skip ablation table from ~/supervisepose_frame_skip_ablation/<robot>/<sequence>/<mode>/summary.json."""
import csv
import json
import sys
from collections import OrderedDict
from pathlib import Path

ROOT = Path(sys.argv[1]) if len(sys.argv) > 1 else Path.home() / "supervisepose_frame_skip_ablation"
ORDER = ["bottle_1", "bottle_2", "bottle_3", "charge_1", "charge_2", "door_lever_1", "door_lever_2",
         "storage_container_1", "storage_container_2", "trash_can_1", "trash_can_2", "trash_can_3"]
MODES = ["foundationpose", "supervisepose"]

rows = []
for seq in ORDER:
    found = list(ROOT.glob(f"*/{seq}"))
    robot = found[0].parent.name if found else "?"
    row = OrderedDict(sequence=seq, robot=robot)
    for mode in MODES:
        f = ROOT / robot / seq / mode / "summary.json"
        s = json.loads(f.read_text()) if f.exists() else None
        p = "fp" if mode == "foundationpose" else "sp"
        if s is None:
            row.update({f"{p}_failures": None, f"{p}_recoveries": None, f"{p}_unrecovered": None, f"{p}_checks": None,
                        f"{p}_checks_in_failure": None, f"{p}_target": None, f"{p}_stop": "missing"})
            continue
        row.update({f"{p}_failures": s["failures"], f"{p}_recoveries": s["recoveries"], f"{p}_unrecovered": s["unrecovered_at_end"],
                    f"{p}_checks": s["reset_checks"], f"{p}_checks_in_failure": s["checks_in_failure"], f"{p}_target": s.get("tracked_target"),
                    f"{p}_stop": s["stop_reason"]})
    rows.append(row)

out = ROOT / "frame_skip_ablation_results.csv"
with open(out, "w", newline="") as fh:
    w = csv.DictWriter(fh, fieldnames=list(rows[0].keys()))
    w.writeheader()
    w.writerows(rows)

def cat(seq):
    return seq.rsplit("_", 1)[0]

def fmt(v):
    return "-" if v is None else str(v)

print(f"{'sequence':22s} {'robot':5s} | {'FP fail':>7s} {'FP rec':>6s} {'FP lost%':>8s} | {'SP fail':>7s} {'SP rec':>6s} {'SP lost%':>8s} | targets")
tot = {k: 0 for k in ["fpf", "fpr", "spf", "spr", "fpc", "fpcf", "spc", "spcf"]}
cats = OrderedDict()
for r in rows:
    lost = lambda c, cf: "-" if not c else f"{100 * cf / c:.0f}%"
    print(f"{r['sequence']:22s} {r['robot']:5s} | {fmt(r['fp_failures']):>7s} {fmt(r['fp_recoveries']):>6s} {lost(r['fp_checks'], r['fp_checks_in_failure']):>8s} | "
          f"{fmt(r['sp_failures']):>7s} {fmt(r['sp_recoveries']):>6s} {lost(r['sp_checks'], r['sp_checks_in_failure']):>8s} | {r['fp_target']} / {r['sp_target']}")
    c = cats.setdefault(cat(r["sequence"]), {k: 0 for k in tot})
    for key, col in [("fpf", "fp_failures"), ("fpr", "fp_recoveries"), ("spf", "sp_failures"), ("spr", "sp_recoveries"),
                     ("fpc", "fp_checks"), ("fpcf", "fp_checks_in_failure"), ("spc", "sp_checks"), ("spcf", "sp_checks_in_failure")]:
        v = r[col] or 0
        c[key] += v
        tot[key] += v

print("\nper category (failures / recoveries / % of checks spent failed):")
for name, c in list(cats.items()) + [("OVERALL", tot)]:
    fl = lambda a, b: f"{100 * b / a:.0f}%" if a else "-"
    print(f"{name:20s} FoundationPose {c['fpf']:3d} / {c['fpr']:3d} / {fl(c['fpc'], c['fpcf']):>4s}   SupervisePose {c['spf']:3d} / {c['spr']:3d} / {fl(c['spc'], c['spcf']):>4s}")
print(f"\nCSV: {out}")
