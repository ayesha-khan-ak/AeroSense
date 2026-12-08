"""Write data/geofence/mast_demo_zones.json: three circular 3-D zones centred on the sensor mast,
sized to the real MMAUD flight envelope (horizontal 0-17.5 m from the rig, 15-34 m above ground).
Run once from the repo root:  python tools/build_mast_zones.py   (prints how often each level occurs)."""
import json, math, sys
from pathlib import Path
ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
import geo

ZONES = [  # id, name, kind, radius_m, min_alt_m, max_alt_m, color  (alt = metres above ground)
    ("monitor", "Sensor Monitoring Area", "monitoring", 14.0, 0.0, 40.0, "#ffa502"),
    ("restricted", "Restricted Airspace", "restricted", 10.0, 0.0, 35.0, "#ff4757"),
    ("critical", "No-Fly Core", "critical", 4.0, 0.0, 35.0, "#a55eea"),
]
N_VERTICES = 36

def circle(lat0, lon0, h0, r):
    ring = []
    for i in range(N_VERTICES):
        a = 2 * math.pi * i / N_VERTICES
        lat, lon, _ = geo.enu_to_geodetic(r * math.sin(a), r * math.cos(a), 0.0, lat0, lon0, h0)
        ring.append([round(lon, 7), round(lat, 7)])
    return ring + [ring[0]]

def main():
    site = json.loads((ROOT / "data/site_config.json").read_text())
    s = site["sensor_site"]
    feats = [{"type": "Feature", "id": zid,
              "properties": {"name": name, "kind": kind, "min_alt_m": lo, "max_alt_m": hi, "color": col},
              "geometry": {"type": "Polygon", "coordinates": [circle(s["lat"], s["lon"], s.get("height_agl", 15.0), r)]}}
             for zid, name, kind, r, lo, hi, col in ZONES]
    out = ROOT / "data/geofence/mast_demo_zones.json"
    out.write_text(json.dumps({"type": "FeatureCollection", "name": "AeroSense demo zones (around sensor mast)",
                               "features": feats}, indent=1))
    print("wrote", out.relative_to(ROOT))

if __name__ == "__main__":
    main()
