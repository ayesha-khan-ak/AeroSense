"""Build data/replay_ticks.json: one entry per 0.2 s tick, all four sensors of the SAME moment.
Inputs (already in the repo, read-only):
  results/fusion/predictions/fusion_temporal.csv   (split == 'test' rows = the 1,039 replay ticks)
  tests/server_export/data/sync_index.csv          (tick order: tick, t_rel, drone, window, leica_t, frame)
  data/mmaud_real_feed.json                        (same order as sync_index: class_probs + camera box)
Standard library only.  Run once from the repo root:  python tools/build_replay_ticks.py"""
import csv, json, math
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
CLASSES = ["Avata", "M300", "Mavic2", "Mavic3", "Pham4"]          # index order of *_pred columns
SENSORS = ["lidar", "radar", "camera", "audio"]
FEED_KEY = {"lidar": "avia", "radar": "radar", "camera": "camera", "audio": "audio"}

def num(v):
    try:
        f = float(v)
        return None if math.isnan(f) else f
    except (TypeError, ValueError):
        return None

def main():
    rows = {}
    with open(ROOT / "results/fusion/predictions/fusion_temporal.csv", newline="") as f:
        for r in csv.DictReader(f):
            if r["split"] == "test":
                rows[(r["drone"], int(float(r["window"])))] = r
    sync = list(csv.DictReader(open(ROOT / "tests/server_export/data/sync_index.csv", newline="")))
    feed = json.loads((ROOT / "data/mmaud_real_feed.json").read_text())
    assert len(sync) == len(feed) == len(rows) == 1039, (len(sync), len(feed), len(rows))
    ticks = []
    for k, (s, w) in enumerate(zip(sync, feed)):
        key = (s["drone"], int(s["window"]))
        assert key == (w["drone_true"], w["window"]), f"order mismatch at tick {k}"
        r = rows[key]
        t = {"tick": k, "t_rel": round(k * 0.2, 1), "flight": s["drone"], "window": key[1],
             "leica_t": float(s["leica_t"]), "frame": s["frame"],
             "gt": [round(num(r[f"gt_{a}"]), 3) for a in "xyz"]}           # evaluation ONLY
        for sn in SENSORS:
            pos = [num(r[f"{sn}_{a}"]) for a in "xyz"]
            pred = int(float(r[f"{sn}_pred"])) if num(r[f"{sn}_pred"]) is not None else -1
            fs = w["sensors"][FEED_KEY[sn]]
            t[sn] = {"pos": None if None in pos else [round(v, 3) for v in pos],
                     "pred": CLASSES[pred] if pred >= 0 else None,
                     "conf": None if num(r[f"{sn}_conf"]) is None else round(num(r[f"{sn}_conf"]), 3),
                     "class_probs": fs.get("class_probs")}
        t["camera"]["det"] = r["camera_det"] in ("True", "true", "1")
        t["camera"]["box"] = w["sensors"]["camera"].get("box")
        fp = [num(r[f"fused_{a}"]) for a in "xyz"]
        t["offline"] = {"fused_pos": None if None in fp else [round(v, 3) for v in fp],
                        "fused_type": r["fused_type"] or None,
                        "confirmed": r["confirmed"] in ("True", "true", "1")}
        ticks.append(t)
    flights = []
    for t in ticks:
        if not flights or flights[-1]["name"] != t["flight"]:
            flights.append({"name": t["flight"], "first_tick": t["tick"], "n": 0})
        flights[-1]["n"] += 1
    out = {"meta": {"source": "MMAUD V1, strict temporal test split (never seen in training)",
                    "clock_hz": 5, "classes": CLASSES, "frame_root": "data/test_frames",
                    "position_frame": "Leica, metres, sensor rig at origin, z up",
                    "flights": flights, "n_ticks": len(ticks)},
           "ticks": ticks}
    (ROOT / "data/replay_ticks.json").write_text(json.dumps(out, separators=(",", ":")))
    print(f"wrote data/replay_ticks.json: {len(ticks)} ticks, flights {[(f['name'], f['n']) for f in flights]}")

if __name__ == "__main__":
    main()
