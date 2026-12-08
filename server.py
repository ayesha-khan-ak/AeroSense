# ============================================================
#  AeroSense Server  (FastAPI)
#
#  Replay engine streams 1,039 time-synchronized ticks of real
#  MMAUD held-out flights (5 drones × 4 sensors) to the dashboard.
#  Each tick carries the same 0.2 s window for camera, LiDAR,
#  radar and audio — no inter-sensor timing mismatch.
#
#  Fusion uses the deployed Kalman + Bayesian pipeline (fusion.py),
#  reproducing the offline evaluation (97.7 % position hit rate,
#  100 % type accuracy, 98.1 % confirmed rate).
#
#  Run:   python server.py              (waits for dashboard to click Start)
#         python server.py --sim        (also runs the built-in virtual drone)
#  Open:  http://127.0.0.1:8000/dashboard
# ============================================================

import argparse
import asyncio
import base64
import json
import math
import os
import sqlite3
import threading
import time
from contextlib import asynccontextmanager
from pathlib import Path

from fastapi import FastAPI, WebSocket, WebSocketDisconnect, Request
from fastapi.responses import JSONResponse, FileResponse, Response
from fastapi.middleware.cors import CORSMiddleware
from fastapi.staticfiles import StaticFiles

import geo
from geofence import GeofenceMonitor, TrackSample, load_zones, save_zones, zones_from_api, LEVELS
from mavlink_lite import MavlinkParser, MAV_TYPE_GCS, MAV_MODE_FLAG_SAFETY_ARMED
from qgc_plan import build_plan, parse_plan

# ---------- Settings ----------
HERE = Path(__file__).parent
MAVLINK_PORT = 14445
SITE_FILE = HERE / "data" / "site_config.json"
ZONES_FILE = HERE / "data" / "geofence" / "fast_campus_zones.json"
MISSION_FILE = HERE / "data" / "missions" / "fast_intruder_demo.plan"
DB_FILE = HERE / "data" / "aerosense_events.db"
FUSION_CONFIG_FILE = HERE / "models" / "fusion_config.json"
TELEMETRY_HZ = 5
LINK_TIMEOUT_S = 3.0
RUN_SIM = os.environ.get("AEROSENSE_SIM", "0") == "1"

CLASSES = ["Avata", "M300", "Mavic2", "Mavic3", "Pham4"]
MMAUD_TO_CAMERA = {"Avata": "Avata", "M300": "M300", "Mavic2": "Mavic_2",
                   "Mavic3": "Mavic_3", "Pham4": "Phantom_4"}


def load_site():
    return json.loads(SITE_FILE.read_text(encoding="utf-8"))


# ======================================================== coordinate conversion ====

def leica_to_map(xyz, site, heading_deg=0.0):
    """Leica XYZ (metres, sensor rig at origin, z up) -> map dict."""
    x, y, z = float(xyz[0]), float(xyz[1]), float(xyz[2])
    e, n, u = geo.sensor_xyz_to_enu(x, y, z, heading_deg)
    lat, lon, alt = geo.enu_to_geodetic(e, n, u, site["lat"], site["lon"],
                                        site.get("height_agl", 0.0))
    rng, az, el = geo.enu_to_polar(e, n, u)
    return {
        "lat": round(lat, 7), "lon": round(lon, 7),
        "alt_msl": round(alt + 510.0, 1),
        "alt_rel": round(alt, 1),
        "range_m": round(rng, 1),
        "azimuth_deg": round(az, 1),
        "elevation_deg": round(el, 1),
        "heading": round(az, 1),
        "groundspeed": 0.0, "climb": 0.0,
        "vn": 0, "ve": 0, "vd": 0,
    }


# ======================================================== event store ====

class EventStore:
    def __init__(self, path: Path):
        self.lock = threading.Lock()
        self.db = sqlite3.connect(str(path), check_same_thread=False)
        self.db.execute("""CREATE TABLE IF NOT EXISTS events (
            id INTEGER PRIMARY KEY AUTOINCREMENT, ts REAL, kind TEXT, level INTEGER,
            level_name TEXT, zone TEXT, message TEXT, lat REAL, lon REAL, alt REAL,
            camera_confirmed INTEGER, source TEXT,
            drone_type TEXT, confidence REAL, contributing_sensors TEXT)""")
        self.db.commit()
        for col, ctype in [("drone_type", "TEXT"), ("confidence", "REAL"), ("contributing_sensors", "TEXT"), ("category", "TEXT")]:
            try:
                self.db.execute(f"ALTER TABLE events ADD COLUMN {col} {ctype}")
                self.db.commit()
            except sqlite3.OperationalError:
                pass

    def clear_session(self):
        with self.lock:
            self.db.execute("DELETE FROM events")
            try:
                self.db.execute("DELETE FROM sqlite_sequence WHERE name='events'")
            except sqlite3.OperationalError:
                pass
            self.db.commit()

    ALERT_KINDS = {"ZONE_ENTER", "ZONE_EXIT", "LEVEL_CHANGE", "DETECTION", "TRACK_LOST"}

    def add(self, ev: dict, pos: dict | None = None, source: str = "geofence") -> dict:
        pos = pos or {}
        kind = ev.get("kind", "INFO")
        category = "alert" if kind in self.ALERT_KINDS else "activity"
        row = {"ts": time.time(), "kind": kind, "level": int(ev.get("level", 0)),
               "level_name": ev.get("level_name", LEVELS[int(ev.get("level", 0))]),
               "zone": ev.get("zone", ""), "message": ev.get("message", ""),
               "lat": pos.get("lat"), "lon": pos.get("lon"),
               "alt": pos.get("alt_rel", pos.get("alt")),
               "camera_confirmed": int(bool(ev.get("camera_confirmed"))), "source": source,
               "drone_type": ev.get("drone_type", ""),
               "confidence": ev.get("confidence"),
               "contributing_sensors": ev.get("contributing_sensors", ""),
               "category": category}
        with self.lock:
            cur = self.db.execute(
                "INSERT INTO events (ts,kind,level,level_name,zone,message,lat,lon,alt,camera_confirmed,source,"
                "drone_type,confidence,contributing_sensors,category)"
                " VALUES (:ts,:kind,:level,:level_name,:zone,:message,:lat,:lon,:alt,:camera_confirmed,:source,"
                ":drone_type,:confidence,:contributing_sensors,:category)", row)
            self.db.commit()
            row["id"] = cur.lastrowid
        return row

    def recent(self, limit: int = 200) -> list[dict]:
        with self.lock:
            cur = self.db.execute("SELECT id,ts,kind,level,level_name,zone,message,lat,lon,alt,"
                                  "camera_confirmed,source,drone_type,confidence,contributing_sensors,category"
                                  " FROM events ORDER BY id DESC LIMIT ?", (limit,))
            cols = [c[0] for c in cur.description]
            return [dict(zip(cols, r)) for r in cur.fetchall()]

    def stats(self) -> dict:
        with self.lock:
            rows = self.db.execute("SELECT level_name, COUNT(*) FROM events WHERE kind IN "
                                   "('ZONE_ENTER','LEVEL_CHANGE','DETECTION') GROUP BY level_name").fetchall()
        return {k: v for k, v in rows}


# ======================================================== hub / telemetry ====

class Hub:
    def __init__(self):
        self.clients: set[asyncio.Queue] = set()

    def broadcast(self, msg: dict):
        if not self.clients:
            return
        text = json.dumps(msg, separators=(",", ":"))
        for q in list(self.clients):
            if q.full():
                try:
                    q.get_nowait()
                except asyncio.QueueEmpty:
                    pass
            q.put_nowait(text)


class Telemetry:
    def __init__(self):
        self.vehicle_sysid = None
        self.autopilot = None
        self.armed = False
        self.pos = None
        self.groundspeed = 0.0
        self.climb = 0.0
        self.battery = None
        self.gps_fix = None
        self.sats = None
        self.last_seen = 0.0
        self.packets = 0
        self.rate = 0.0
        self.source = ""
        self._rate_t0, self._rate_n = time.time(), 0

    def link_ok(self) -> bool:
        return self.pos is not None and time.time() - self.last_seen < LINK_TIMEOUT_S

    def handle(self, msg, addr):
        if msg.name == "HEARTBEAT":
            if msg.type == MAV_TYPE_GCS:
                return
            if self.vehicle_sysid is None:
                self.vehicle_sysid = msg.sysid
                print(f"[mavlink] vehicle sysid {msg.sysid} from {addr[0]}:{addr[1]}")
            if msg.sysid == self.vehicle_sysid:
                self.armed = bool(msg.base_mode & MAV_MODE_FLAG_SAFETY_ARMED)
                self.autopilot = {12: "PX4", 3: "ArduPilot"}.get(msg.autopilot, f"autopilot {msg.autopilot}")
        if self.vehicle_sysid is not None and msg.sysid != self.vehicle_sysid:
            return
        self.packets += 1
        self._rate_n += 1
        now = time.time()
        if now - self._rate_t0 >= 2.0:
            self.rate = self._rate_n / (now - self._rate_t0)
            self._rate_t0, self._rate_n = now, 0
        self.source = f"udp {addr[0]}:{addr[1]}"
        if msg.name == "GLOBAL_POSITION_INT":
            self.last_seen = now
            self.pos = {"lat": msg.lat / 1e7, "lon": msg.lon / 1e7, "alt_msl": msg.alt / 1000,
                        "alt_rel": msg.relative_alt / 1000, "vn": msg.vx / 100, "ve": msg.vy / 100,
                        "vd": msg.vz / 100,
                        "heading": (msg.hdg / 100) if msg.hdg != 65535 else None}
            self.climb = -msg.vz / 100
            self.groundspeed = (msg.vx ** 2 + msg.vy ** 2) ** 0.5 / 100
        elif msg.name == "VFR_HUD":
            self.groundspeed, self.climb = msg.groundspeed, msg.climb
        elif msg.name == "SYS_STATUS":
            self.battery = msg.battery_remaining if msg.battery_remaining >= 0 else None
        elif msg.name == "GPS_RAW_INT":
            self.gps_fix, self.sats = msg.fix_type, msg.satellites_visible


class MavlinkUDP(asyncio.DatagramProtocol):
    def __init__(self, telemetry: Telemetry):
        self.t = telemetry
        self.parsers: dict = {}

    def datagram_received(self, data, addr):
        if S and S.selected_route and S.sim and addr != ("127.0.0.1", S.sim.sock.getsockname()[1]):
            return
        p = self.parsers.setdefault(addr, MavlinkParser())
        for msg in p.feed(data):
            self.t.handle(msg, addr)


# ======================================================== replay engine ====

class ReplayEngine:
    """Streams 1,039 time-synchronized ticks from replay_ticks.json.
    Each tick carries the same 0.2 s window for all 4 sensors."""

    def __init__(self):
        self.ticks: list = []
        self.meta: dict = {}
        self.running = False
        self.looping = False
        self.current_tick = 0
        self.fusion = None
        self._prev_flight = None
        self._track: list = []
        self._stats = {"frames": 0, "detections": 0, "max_level": 0,
                       "pos_hits": 0, "type_hits": 0, "confirmed": 0}

    def load(self, replay_file: Path, fusion_cfg_file: Path):
        data = json.loads(replay_file.read_text(encoding="utf-8"))
        self.ticks = data["ticks"]
        self.meta = data["meta"]
        cfg = json.loads(fusion_cfg_file.read_text(encoding="utf-8"))
        from fusion import DeployedFusion
        self.fusion = DeployedFusion(cfg)
        print(f"[replay] loaded {len(self.ticks)} ticks, {len(self.meta.get('flights', []))} flights")

    @property
    def loaded(self):
        return bool(self.ticks)

    def start(self):
        self.running = True
        self.current_tick = 0
        self._prev_flight = None
        self._track.clear()
        self._stats = {"frames": 0, "detections": 0, "max_level": 0,
                       "pos_hits": 0, "type_hits": 0, "confirmed": 0}
        if self.fusion:
            self.fusion.reset()

    def stop(self):
        self.running = False

    def status(self) -> dict:
        return {
            "loaded": self.loaded,
            "running": self.running,
            "looping": self.looping,
            "tick": self.current_tick,
            "total": len(self.ticks),
            "flights": self.meta.get("flights", []),
            "stats": self._stats,
        }

    def process_tick(self, state, mission_ranges=None, camera_tick=None) -> dict | None:
        """Process one tick. Returns message dict or None when done."""
        if not self.running or not self.ticks:
            return None
        if self.current_tick >= len(self.ticks):
            if self.looping:
                self.current_tick = 0
                self._prev_flight = None
                if self.fusion:
                    self.fusion.reset()
            else:
                self.running = False
                return None

        t = self.ticks[self.current_tick]
        if camera_tick is not None:
            t = {**t, "camera": camera_tick["camera"]}
        site = state.site["sensor_site"]
        heading = state.site.get("replay", {}).get("scene_heading_deg", 0.0)

        # Reset fusion at flight boundaries
        if t["flight"] != self._prev_flight:
            if self.fusion:
                self.fusion.reset()
            self._prev_flight = t["flight"]

        # Prepare sensor inputs for fusion — respect sensor toggles
        det_ranges = state.site.get("detection_ranges", {})
        pos = {}
        pred = {}
        sensor_in_range = {}
        for s in ("lidar", "radar", "camera", "audio"):
            sd = t[s]
            enabled = state.sensor_enabled.get(s, True)
            # Check if drone is within this sensor's detection range
            raw_pos = sd["pos"]
            if raw_pos is not None and det_ranges.get(s):
                import math as _m
                dist = _m.sqrt(raw_pos[0]**2 + raw_pos[1]**2 + raw_pos[2]**2)
                sensor_in_range[s] = dist <= det_ranges[s]
            else:
                sensor_in_range[s] = True
            if mission_ranges is not None:
                sensor_in_range[s] = mission_ranges[s]["in_range"]
            if enabled and sensor_in_range.get(s, True):
                pos[s] = raw_pos if mission_ranges is None or s != "camera" or sd.get("det") else None
                p = sd.get("pred") if mission_ranges is None or s != "camera" or sd.get("det") else None
                pred[s] = CLASSES.index(p) if (p and p in CLASSES) else -1
            else:
                pos[s] = None
                pred[s] = -1

        lidar_on = state.sensor_enabled.get("lidar", True) and sensor_in_range.get("lidar", True)
        cam_on = state.sensor_enabled.get("camera", True) and sensor_in_range.get("camera", True)
        det_for_confirm = (lidar_on and t["lidar"]["pos"] is not None) or (cam_on and t["camera"].get("det", False))
        fusion_result = self.fusion.step(t["window"], pos, pred, det_for_confirm) if self.fusion else {}

        # Convert fused position to map
        fused_map = None
        if fusion_result.get("position"):
            fused_map = leica_to_map(fusion_result["position"], site, heading)
            # Compute groundspeed from velocity
            vel = fusion_result.get("velocity")
            if vel:
                vx, vy, vz = vel
                fused_map["groundspeed"] = round(math.sqrt(vx**2 + vy**2), 2)
                fused_map["climb"] = round(vz, 2)

        # Convert per-sensor positions to map
        sensor_map = {}
        for s in ("lidar", "radar", "camera", "audio"):
            if t[s]["pos"]:
                sensor_map[s] = leica_to_map(t[s]["pos"], site, heading)

        # Ground truth for evaluation
        gt_map = None
        if t.get("gt") and None not in t["gt"]:
            gt_map = leica_to_map(t["gt"], site, heading)

        # Predicted intruder path (+1 to +5 seconds)
        predicted_path = []
        if fusion_result.get("position") and fusion_result.get("velocity"):
            px, py, pz = fusion_result["position"]
            vx, vy, vz = fusion_result["velocity"]
            for dt in (1, 2, 3, 4, 5):
                fp = [px + vx * dt, py + vy * dt, pz + vz * dt]
                pm = leica_to_map(fp, site, heading)
                predicted_path.append([pm["lat"], pm["lon"], pm["alt_rel"]])

        # Geofence check on fused position
        geofence_status = None
        geofence_events = []
        if fused_map and mission_ranges is None:
            sample = TrackSample(
                time.time(), fused_map["lat"], fused_map["lon"],
                fused_map["alt_rel"], fused_map.get("groundspeed", 0),
                fused_map.get("climb", 0), fused_map.get("heading", 0))
            geofence_status, geofence_events = state.monitor.update(
                sample, t["camera"].get("det", False))

        # Log geofence events
        for ev in geofence_events:
            if fusion_result.get("fused_type"):
                ev["drone_type"] = fusion_result["fused_type"]
                ev["confidence"] = max((fusion_result.get("class_probs") or {}).values(), default=0)
                ev["contributing_sensors"] = ",".join(
                    s for s, u in fusion_result.get("used", {}).items() if u)
            state.hub.broadcast({"type": "event", "event": state.events.add(ev, fused_map)})

        # Build track history
        if fused_map and mission_ranges is None:
            lvl = geofence_status["level"] if geofence_status else 0
            self._track.append([fused_map["lat"], fused_map["lon"], fused_map["alt_rel"], lvl])
            if len(self._track) > 600:
                del self._track[:-600]

        # Update stats
        self._stats["frames"] += 1
        if fusion_result.get("fused_type"):
            self._stats["detections"] += 1
        if geofence_status:
            self._stats["max_level"] = max(self._stats["max_level"], geofence_status.get("level", 0))
        # Evaluation against offline results
        if fusion_result.get("position") and t.get("gt") and None not in t["gt"]:
            diff = sum((a - b)**2 for a, b in zip(fusion_result["position"], t["gt"]))**0.5
            if diff < 1.0:
                self._stats["pos_hits"] += 1
        if fusion_result.get("fused_type") and t.get("offline", {}).get("fused_type"):
            if fusion_result["fused_type"] == t["offline"]["fused_type"]:
                self._stats["type_hits"] += 1
        if fusion_result.get("confirmed"):
            self._stats["confirmed"] += 1

        # Build sensor status for each sensor
        sensors_msg = {}
        for s in ("lidar", "radar", "camera", "audio"):
            sd = t[s]
            enabled = state.sensor_enabled.get(s, True)
            in_range = sensor_in_range.get(s, True)
            detected = enabled and in_range and (bool(sd.get("det")) if s == "camera" and mission_ranges is not None else (sd["pos"] is not None or (s == "camera" and sd.get("det"))))
            sm = sensor_map.get(s) if (enabled and in_range and (mission_ranges is None or detected)) else None
            if not enabled:
                msg = f"{s} · DISABLED BY OPERATOR"
            elif not in_range:
                msg = f"{s} · OUT OF RANGE"
            elif detected:
                msg = f"{s} · tick {self.current_tick}"
            else:
                msg = f"{s} · no detection"
            sensors_msg[s] = {
                "sensor": s, "available": enabled and in_range,
                "enabled": enabled, "in_range": in_range,
                "detected": detected,
                "position": sm,
                "pred": sd.get("pred") if (enabled and in_range) else None,
                "conf": sd.get("conf") if (enabled and in_range) else None,
                "class_probs": sd.get("class_probs") if (enabled and in_range) else None,
                "reliability": fusion_result.get("reliability", {}).get(s),
                "used": fusion_result.get("used", {}).get(s, False),
                "message": msg,
                "detections": [{
                    "lat": sm["lat"], "lon": sm["lon"], "alt": sm["alt_rel"],
                    "range": sm["range_m"], "azimuth": sm["azimuth_deg"],
                    "elevation": sm["elevation_deg"],
                    "confidence": sd.get("conf") if mission_ranges is not None else (sd.get("conf") or 0.5),
                    "track_id": 1, "label": "drone",
                }] if sm else [],
            }

        # Build fusion message
        fusion_msg = None
        if fusion_result.get("position") or fusion_result.get("fused_type"):
            contributing = [s for s, u in fusion_result.get("used", {}).items() if u]
            drone_type_mm = fusion_result.get("fused_type", "")
            drone_type_cam = MMAUD_TO_CAMERA.get(drone_type_mm, drone_type_mm)
            probs = fusion_result.get("class_probs") or {}
            conf = max(probs.values(), default=0)
            fusion_msg = {
                "detected": True,
                "track_id": 1,
                "drone_type": drone_type_cam,
                "drone_type_mmaud": drone_type_mm,
                "confidence": round(conf, 4),
                "position": {"lat": fused_map["lat"], "lon": fused_map["lon"],
                             "alt": fused_map["alt_rel"]} if fused_map else None,
                "contributing_sensors": contributing,
                "sensor_count": len(contributing),
                "class_posterior": probs,
                "confirmed": fusion_result.get("confirmed", False),
                "reliability": fusion_result.get("reliability"),
                "sensor_details": {s: sensors_msg[s] for s in ("lidar", "radar", "camera", "audio")},
                "fusion_method": "kalman_bayesian_deployed",
            }

        # Camera info for dashboard header
        cam_drone = cam_on and t["camera"].get("det", False)
        cam_pred = t["camera"].get("pred")
        cam_conf = t["camera"].get("conf") or 0.0
        cam_type = MMAUD_TO_CAMERA.get(cam_pred, t["flight"]) if cam_pred else t["flight"]

        # Build telemetry message
        msg = {
            "type": "telemetry",
            "link": "REPLAY",
            "source": "replay",
            "rate_hz": TELEMETRY_HZ,
            "packets": self.current_tick,
            "autopilot": "Replay",
            "sysid": 1,
            "armed": True,
            "battery": None,
            "gps_fix": 3,
            "sats": 0,
            "data_mode": "REPLAY",
            "tick": self.current_tick,
            "total_ticks": len(self.ticks),
            "flight": t["flight"],
            "t_rel": t["t_rel"],
            "camera": {
                "drone": cam_drone,
                "confidence": cam_conf if cam_on else 0,
                "drone_type": cam_type if cam_on else "",
                "box": t["camera"].get("box") if cam_on else None,
            },
            "sensors": sensors_msg,
            "fusion": fusion_msg,
            "geofence": geofence_status,
            "predicted_path": predicted_path,
            "replay_status": self.status(),
        }

        if fused_map:
            msg["drone"] = fused_map
        elif gt_map:
            msg["drone"] = gt_map

        # Offline evaluation for dashboard
        msg["offline"] = t.get("offline")
        msg["gt"] = gt_map

        self.current_tick += 1
        return msg


# ======================================================== state ====

class State:
    def __init__(self):
        self.site = load_site()
        self.events = EventStore(DB_FILE)
        self.hub = Hub()
        self.tel = Telemetry()
        self.link_was_ok = False
        self.sim = None
        self.selected_route = None
        self.mission_generation = 0
        self.sim_thread = None
        self.arrival_logged = False
        self.mission_detected = set()
        self.mission_replay_active = False
        self.sensor_enabled = {"radar": True, "lidar": True, "audio": True, "camera": True}
        self.data_mode = "REPLAY"
        self.replay = ReplayEngine()

        # Load zones: prefer mast demo zones from site_config, fallback to campus zones
        replay_cfg = self.site.get("replay", {})
        mast_zones_file = HERE / replay_cfg.get("zones_file", "data/geofence/mast_demo_zones.json")
        if mast_zones_file.exists():
            self.zones = load_zones(mast_zones_file)
            self._zones_file = mast_zones_file
            print(f"[geofence] loaded {len(self.zones)} mast-centered zones from {mast_zones_file}")
        elif ZONES_FILE.exists():
            self.zones = load_zones(ZONES_FILE)
            self._zones_file = ZONES_FILE
            print(f"[geofence] loaded {len(self.zones)} campus zones from {ZONES_FILE}")
        else:
            self.zones = []
            self._zones_file = ZONES_FILE

        # Single geofence monitor with parameters from site_config
        gf_cfg = self.site.get("geofence", {})
        self.monitor = GeofenceMonitor(
            self.zones,
            warn_distance_m=gf_cfg.get("warn_distance_m", 3.0),
            warn_time_s=gf_cfg.get("warn_time_s", 5.0),
            confirm_samples=gf_cfg.get("confirm_samples", 2),
            vertical_margin_m=gf_cfg.get("vertical_margin_m", 5.0),
        )

        # Load replay data
        replay_file = HERE / replay_cfg.get("file", "data/replay_ticks.json")
        if replay_file.exists() and FUSION_CONFIG_FILE.exists():
            self.replay.load(replay_file, FUSION_CONFIG_FILE)
        else:
            print(f"[replay] WARNING: missing replay data ({replay_file}) or fusion config ({FUSION_CONFIG_FILE})")

    def mission(self) -> dict:
        try:
            path = mission_catalog()[self.selected_route] if self.selected_route else MISSION_FILE
            p = parse_plan(json.loads(path.read_text(encoding="utf-8")))
        except Exception as e:
            return {"error": str(e), "waypoints": [], "home": None}
        p["file"] = path.name
        p["generation"] = self.mission_generation
        p["selected_route"] = self.selected_route
        return p


S: State | None = None


# ============================================================ loops ====

async def replay_loop():
    """5 Hz replay: one tick per 0.2 s, synchronized sensors + camera."""
    period = 1.0 / TELEMETRY_HZ
    frame_root = HERE / S.replay.meta.get("frame_root", "data/test_frames")
    while True:
        if S.selected_route or not S.replay.running:
            await asyncio.sleep(0.1)
            continue

        msg = S.replay.process_tick(S)
        if msg is None:
            S.replay.running = False
            S.hub.broadcast({"type": "replay_done", "stats": S.replay._stats})
            S.hub.broadcast({"type": "replay_stopped"})
            S.events.add({"kind": "REPLAY_DONE", "level": 0,
                          "message": f"Replay finished — {S.replay._stats['frames']} ticks"}, source="system")
            continue

        # Send camera frame — suppress drone overlay when camera disabled or out of range
        tick_idx = msg.get("tick", 0)
        cam_enabled = S.sensor_enabled.get("camera", True)
        cam_in_range = msg.get("sensors", {}).get("camera", {}).get("in_range", True)
        cam_active = cam_enabled and cam_in_range
        if tick_idx < len(S.replay.ticks):
            t = S.replay.ticks[tick_idx]
            frame_path = frame_root / t["frame"]
            if frame_path.exists() and S.hub.clients:
                try:
                    img_b64 = base64.b64encode(frame_path.read_bytes()).decode("ascii")
                    mime = "image/png" if frame_path.suffix.lower() == ".png" else "image/jpeg"
                    S.hub.broadcast({
                        "type": "frame",
                        "index": tick_idx,
                        "total": len(S.replay.ticks),
                        "frame_name": t["frame"],
                        "drone_type": MMAUD_TO_CAMERA.get(t["flight"], t["flight"]),
                        "image": f"data:{mime};base64,{img_b64}",
                        "drone": t["camera"].get("det", False) if cam_active else False,
                        "confidence": (t["camera"].get("conf") or 0.0) if cam_active else 0.0,
                        "box": t["camera"].get("box") if cam_active else None,
                    })
                except Exception as e:
                    print(f"[replay] frame error: {e}")

        # Send telemetry
        S.hub.broadcast(msg)
        await asyncio.sleep(period)


async def telemetry_loop():
    """Background: MAVLink link status + geofence when real hardware is connected."""
    period = 1.0 / TELEMETRY_HZ
    while True:
        await asyncio.sleep(period)
        if S.replay.running and not S.selected_route:
            continue
        tel = S.tel
        ok = tel.link_ok()
        if ok != S.link_was_ok:
            ev = {"kind": "LINK_UP" if ok else "LINK_LOST", "level": 0,
                  "message": (f"MAVLink connected ({tel.autopilot or 'vehicle'} "
                              f"sysid {tel.vehicle_sysid}, {tel.source})") if ok
                  else "MAVLink link lost — start replay for demo"}
            S.hub.broadcast({"type": "event", "event": S.events.add(ev, tel.pos, "mavlink")})
            S.link_was_ok = ok

        if not ok:
            continue
        if S.selected_route and S.sim and tel.source != f"udp 127.0.0.1:{S.sim.sock.getsockname()[1]}":
            continue

        p = tel.pos
        msg = {
            "type": "telemetry",
            "link": "OK",
            "source": tel.source,
            "rate_hz": round(tel.rate, 1),
            "packets": tel.packets,
            "autopilot": tel.autopilot,
            "sysid": tel.vehicle_sysid,
            "armed": tel.armed,
            "battery": tel.battery,
            "gps_fix": tel.gps_fix,
            "sats": tel.sats,
            "data_mode": "LIVE",
            "drone": {**p, "groundspeed": round(tel.groundspeed, 2), "climb": round(tel.climb, 2)},
            "camera": {"drone": False, "confidence": 0, "drone_type": ""},
        }

        if S.selected_route and S.sim:
            msg["mission_generation"] = S.mission_generation
            msg["link"] = "SIM"
            msg["mission_paused"] = S.sim.paused.is_set()
            if S.sim.arrived:
                if not S.arrival_logged:
                    S.arrival_logged = True
                    S.replay.stop()
                    S.mission_replay_active = False
                    if S.replay.fusion:
                        S.replay.fusion.reset()
                    S.hub.broadcast({"type":"event","event":S.events.add({"kind":"MISSION_ARRIVED","level":0,"message":"Drone arrived at destination — sensors stopped"},p,"mission")})
                    S.hub.broadcast({"type": "replay_done", "stats": S.replay._stats})
                    S.hub.broadcast({"type": "replay_stopped"})
                msg["data_mode"] = "MISSION_REPLAY"
                msg["sensors"] = {n: {"enabled": False, "in_range": False, "available": False,
                                      "detected": False, "detections": [], "message": "Mission complete"}
                                  for n in ("radar", "lidar", "audio", "camera")}
                msg["fusion"] = None
                msg["camera"] = {"drone": False, "confidence": 0, "drone_type": "", "box": None}
                msg["arrived"] = True
            else:
                ranges = mission_ranges(p)
                msg.update(mission_sensor_tick(ranges))
        sample = TrackSample(time.time(), p["lat"], p["lon"], p["alt_rel"],
                             tel.groundspeed, tel.climb, p.get("heading") or 0.0)
        status, events = S.monitor.update(sample, False)
        msg["geofence"] = status
        for ev in events:
            S.hub.broadcast({"type": "event", "event": S.events.add(ev, p)})

        S.hub.broadcast(msg)


# ============================================================== app ====

@asynccontextmanager
async def lifespan(app):
    global S
    S = State()
    loop = asyncio.get_running_loop()
    transport, _ = await loop.create_datagram_endpoint(
        lambda: MavlinkUDP(S.tel), local_addr=("0.0.0.0", MAVLINK_PORT))
    print(f"[mavlink] listening on udp 0.0.0.0:{MAVLINK_PORT}")
    tasks = [asyncio.create_task(replay_loop()), asyncio.create_task(telemetry_loop())]
    if RUN_SIM:
        from sim_drone import SimDrone
        S.sim = SimDrone(MISSION_FILE, [f"127.0.0.1:{MAVLINK_PORT}"] + SIM_EXTRA_TARGETS)
        S.sim.paused.set()
    S.events.clear_session()
    S.events.add({"kind": "SYSTEM", "level": 0,
                  "message": f"AeroSense server started — {S.data_mode} mode, "
                             f"{len(S.replay.ticks)} ticks loaded"}, source="system")
    try:
        yield
    finally:
        for t in tasks:
            t.cancel()
        if S.sim:
            S.sim.stop()
        transport.close()


SIM_EXTRA_TARGETS: list = []
app = FastAPI(title="AeroSense Server", lifespan=lifespan)
app.add_middleware(CORSMiddleware, allow_origins=["*"], allow_methods=["*"], allow_headers=["*"])
app.mount("/static", StaticFiles(directory=str(HERE / "static")), name="static")


@app.get("/")
def home():
    return {
        "server": "AeroSense server is running",
        "mavlink_udp_port": MAVLINK_PORT,
        "mavlink_link": "OK" if S and S.tel.link_ok() else "WAITING",
        "replay": S.replay.status() if S else {},
        "try": ["/dashboard", "/health", "/info", "/api/replay/status",
                "/api/telemetry", "/api/zones", "/api/mission",
                "/api/export/plan", "/api/events", "/ws"],
    }


@app.get("/dashboard")
def dashboard():
    return FileResponse(HERE / "test_dashboard.html")


@app.get("/health")
def health():
    return {"status": "ok"}


@app.get("/info")
def info():
    return {
        "replay": S.replay.status() if S else {},
        "zones": len(S.zones) if S else 0,
    }


# ---------- replay API ----------

@app.post("/api/replay/start")
def api_replay_start():
    if not S.replay.loaded:
        return JSONResponse({"error": "no replay data loaded"}, status_code=400)
    if S.selected_route:
        S.sim.paused.clear()
        return {"ok":True,"status":S.replay.status()}
    S.replay.start()
    S.events.add({"kind": "REPLAY_START", "level": 0,
                  "message": f"Replay started — {len(S.replay.ticks)} ticks"}, source="system")
    return {"ok": True, "status": S.replay.status()}


@app.post("/api/replay/stop")
def api_replay_stop():
    if S.selected_route: S.sim.paused.set()
    else: S.replay.stop()
    S.events.add({"kind": "REPLAY_STOP", "level": 0, "message": "Replay stopped"}, source="system")
    return {"ok": True, "status": S.replay.status()}


@app.post("/api/replay/loop")
async def api_replay_loop(request: Request):
    body = await request.json()
    S.replay.looping = bool(body.get("loop", not S.replay.looping))
    return {"ok": True, "looping": S.replay.looping, "status": S.replay.status()}


@app.get("/api/replay/status")
def api_replay_status():
    return S.replay.status()


# ---------- legacy frame endpoint ----------

@app.get("/frame/{index}")
def get_frame(index: int):
    if not S.replay.ticks or index < 0 or index >= len(S.replay.ticks):
        return JSONResponse({"error": "frame index out of range"}, status_code=404)
    t = S.replay.ticks[index]
    frame_root = HERE / S.replay.meta.get("frame_root", "data/test_frames")
    frame_path = frame_root / t["frame"]
    if not frame_path.exists():
        return JSONResponse({"error": "frame file not found"}, status_code=404)
    return FileResponse(frame_path)


# ---------- mission / geofence API ----------

@app.get("/api/site")
def api_site():
    return S.site


@app.get("/api/telemetry")
def api_telemetry():
    t = S.tel
    return {"link": "OK" if t.link_ok() else ("REPLAY" if S.replay.running else "WAITING"),
            "source": t.source if t.link_ok() else "replay",
            "position": t.pos, "replay": S.replay.status()}


@app.get("/api/zones")
def api_zones():
    return {"zones": [z.to_api() for z in S.zones]}


@app.put("/api/zones")
async def api_put_zones(request: Request):
    body = await request.json()
    try:
        zones = zones_from_api(body.get("zones", []))
    except (ValueError, TypeError, KeyError) as e:
        return JSONResponse({"error": str(e)}, status_code=400)
    save_zones(S._zones_file, zones, S.site.get("site_name", ""))
    S.zones = zones
    S.monitor.set_zones(zones)
    S.hub.broadcast({"type": "zones", "zones": [z.to_api() for z in zones]})
    S.hub.broadcast({"type": "event", "event": S.events.add(
        {"kind": "CONFIG", "level": 0, "message": f"Geofence updated: {len(zones)} zones"},
        source="operator")})
    return {"ok": True, "zones": [z.to_api() for z in zones]}


@app.get("/api/mission")
def api_mission():
    return S.mission()


def mission_catalog():
    return {p.stem: p for p in sorted(MISSION_FILE.parent.glob("*.plan")) if p.is_file()}

@app.get("/api/missions")
def list_missions():
    result = []
    for key, path in mission_catalog().items():
        try:
            m = parse_plan(json.loads(path.read_text(encoding="utf-8")))
            if len(m["waypoints"]) < 2: continue
            label = {"G10_to_FAST_Mission": "G-10 to FAST University", "I14_to_FAST_Mission": "I-14 to FAST University", "G11_to_FAST_Mission": "G-11 to FAST University"}.get(key, key.replace("_", " "))
            result.append({"id": key, "label": label})
        except (OSError, ValueError, KeyError, TypeError): continue
    return {"missions": result, "selected": S.selected_route}

def mission_ranges(pos):
    result = {}
    for name, default in {"radar":350,"camera":100,"lidar":70,"audio":40}.items():
        cfg = S.site.get("sensors", {}).get(name, {})
        site = cfg if "lat" in cfg and "lon" in cfg else S.site["sensor_site"]
        limit = S.site.get("detection_ranges", {}).get(name, default)
        e,n,u = geo.geodetic_to_enu(pos["lat"],pos["lon"],pos["alt_rel"],site["lat"],site["lon"],site.get("height_agl",0))
        distance = math.sqrt(e*e+n*n+u*u)
        result[name] = {"enabled":S.sensor_enabled.get(name,True),"in_range":distance <= limit,"distance_m":round(distance,1),"limit_m":limit}
    return result


def mission_camera_frame(ranges, paused):
    """Independent Avata camera replay; never invent a detection."""
    mode = ("disabled" if not ranges["camera"]["enabled"] else
            "detection" if ranges["camera"]["in_range"] else "surveillance")
    if getattr(S, "camera_sequence_generation", None) != S.mission_generation:
        S.camera_sequence_generation = S.mission_generation
        S.camera_sequences = {"surveillance": [], "detection": []}
        root = HERE / S.replay.meta.get("frame_root", "data/test_frames")
        for t in S.replay.ticks:
            if t.get("flight") != "Avata" or not (root / t["frame"]).is_file():
                continue
            cam = t["camera"]
            if cam.get("det"):
                S.camera_sequences["detection"].append(t)
            elif not S.camera_sequences["detection"]:
                S.camera_sequences["surveillance"].append(t)
        S.camera_sequence_mode = None
    if S.camera_sequence_mode != mode:
        S.camera_sequence_mode = mode
        S.camera_sequence_index = 0
    seq = S.camera_sequences.get(mode, [])
    if not seq:
        return mode, None
    t = seq[0] if mode == "surveillance" else seq[S.camera_sequence_index % len(seq)]
    if not paused and mode == "detection":
        S.camera_sequence_index += 1
    return mode, t


def send_mission_camera(t, mode, camera):
    if t is None or not S.hub.clients:
        return
    path = HERE / S.replay.meta.get("frame_root", "data/test_frames") / t["frame"]
    try:
        mime = "image/png" if path.suffix.lower() == ".png" else "image/jpeg"
        S.hub.broadcast({"type": "frame", "mission_generation": S.mission_generation,
                         "index": t["tick"], "total": len(S.replay.ticks),
                         "frame_name": t["frame"], "camera_mode": mode,
                         "image": f"data:{mime};base64," + base64.b64encode(path.read_bytes()).decode("ascii"),
                         **camera})
    except OSError as exc:
        print(f"[mission camera] {exc}")


def mission_sensor_tick(ranges):
    active = any(v["enabled"] and v["in_range"] for v in ranges.values())
    paused = S.sim.paused.is_set()
    mode, camera_tick = mission_camera_frame(ranges, paused)
    camera_status = {"camera_mode": mode, "camera_frame_available": camera_tick is not None}
    empty_camera = {"drone": False, "confidence": 0, "drone_type": "", "box": None}
    if mode == "surveillance" and not paused:
        send_mission_camera(camera_tick, mode, empty_camera)
    if active and not paused and S.replay.loaded:
        if not S.mission_replay_active or S.replay.current_tick >= len(S.replay.ticks):
            S.replay.start()
        S.mission_replay_active = True
        recorded = S.replay.process_tick(S, ranges, camera_tick if mode == "detection" and camera_tick else {"camera": {"pos": None, "pred": None, "conf": 0, "det": False, "box": None}})
        if recorded:
            sensors = recorded["sensors"]
            for name, sd in sensors.items():
                sd.update(ranges[name])
                sd["message"] = "Recorded replay: " + sd["message"]
            detected = {n for n,v in sensors.items() if v["detected"]}
            for name in detected - S.mission_detected:
                sd = sensors[name]
                ev = {"kind":"DETECTION","level":0,"message":f"{name.upper()} recorded detection (mission demo)","drone_type":sd.get("pred"),"confidence":sd.get("conf"),"contributing_sensors":name}
                S.hub.broadcast({"type":"event","event":S.events.add(ev,sd.get("position"),"recorded_replay")})
            S.mission_detected = detected
            if mode == "detection":
                send_mission_camera(camera_tick, mode, recorded["camera"])
            return {k:recorded[k] for k in ("sensors","fusion","camera","tick","total_ticks","flight","replay_status")} | {"data_mode":"MISSION_REPLAY"} | camera_status
    if not active:
        S.mission_replay_active = False
        S.replay.stop()
        S.mission_detected.clear()
        if S.replay.fusion: S.replay.fusion.reset()
    return {"data_mode":"MISSION_REPLAY","sensors":{n:{**v,"available":False,"detected":False,"detections":[],"message":"Paused" if paused else "Standby / no recorded feed"} for n,v in ranges.items()},"fusion":None,"camera":empty_camera} | camera_status


@app.get("/api/mission/position")
async def mission_position():
    sim = S.sim
    if not S.selected_route or sim is None: return {"active":False}
    pos = sim.snapshot
    return {"active":True,"generation":S.mission_generation,"drone":pos,"sensors":mission_ranges(pos),"arrived":pos["arrived"],"paused":sim.paused.is_set()}


def stop_selected_mission():
    if not S.selected_route:
        return
    S.sim.stop()
    if S.sim_thread:
        S.sim_thread.join(timeout=2)
    S.sim = None
    S.selected_route = None
    S.tel.__init__()
    S.data_mode = "REPLAY"
    S.hub.broadcast({"type": "mission", "mission": S.mission()})


@app.post("/api/mission/select/{route}")
async def select_route(route: str):
    catalog = mission_catalog()
    if route not in catalog:
        return JSONResponse({"error": "Unknown route"}, status_code=404)
    try:
        plan = json.loads((catalog[route]).read_text(encoding="utf-8"))
        parsed = parse_plan(plan)
        if len(parsed["waypoints"]) < 2:
            raise ValueError("Mission needs two waypoints")
    except (OSError, ValueError, KeyError, TypeError) as e:
        return JSONResponse({"error": str(e)}, status_code=400)
    S.replay.stop()
    if S.sim:
        S.sim.stop()
        if S.sim_thread: S.sim_thread.join(timeout=2)
    from sim_drone import SimDrone
    S.sim = SimDrone(catalog[route], [f"127.0.0.1:{MAVLINK_PORT}"], loop=False)
    S.mission_generation += 1
    S.selected_route = route
    S.arrival_logged = False
    S.mission_detected.clear()
    S.mission_replay_active = False
    S.tel.__init__()
    S.data_mode = "MISSION_REPLAY"
    S.link_was_ok = False
    S.monitor.set_zones(S.zones)
    S.sim_thread = threading.Thread(target=S.sim.run, daemon=True)
    S.sim_thread.start()
    S.hub.broadcast({"type": "mission", "mission": S.mission()})
    S.hub.broadcast({"type": "replay_started"})
    return {"ok": True, "mission": S.mission()}


@app.put("/api/mission")
async def api_put_mission(request: Request):
    body = await request.json()
    try:
        if body.get("fileType") == "Plan":
            parsed = parse_plan(body)
            plan = body
        else:
            wps = [{"lat": float(w["lat"]), "lon": float(w["lon"]), "alt": float(w["alt"])}
                   for w in body.get("waypoints") or []]
            if len(wps) < 2:
                raise ValueError("mission needs at least 2 waypoints")
            home = body.get("home") or [wps[0]["lat"], wps[0]["lon"], S.site.get("ground_alt_msl", 0)]
            plan = build_plan(wps, home, S.zones, float(body.get("cruise_speed", 12)))
            parsed = parse_plan(plan)
        if len(parsed["waypoints"]) < 2:
            raise ValueError("mission needs at least 2 waypoints")
    except (ValueError, TypeError, KeyError, IndexError) as e:
        return JSONResponse({"error": str(e)}, status_code=400)
    MISSION_FILE.write_text(json.dumps(plan, indent=2), encoding="utf-8")
    S.hub.broadcast({"type": "mission", "mission": S.mission()})
    S.hub.broadcast({"type": "event", "event": S.events.add(
        {"kind": "CONFIG", "level": 0,
         "message": f"Mission updated: {len(parsed['waypoints'])} waypoints"}, source="operator")})
    return {"ok": True, "mission": S.mission()}


@app.get("/api/export/plan")
def api_export_plan():
    m = S.mission()
    plan = build_plan([w for w in m["waypoints"] if w.get("command") != 22], m["home"], S.zones,
                      m.get("cruise_speed", 12.0))
    return Response(json.dumps(plan, indent=2), media_type="application/json",
                    headers={"Content-Disposition": 'attachment; filename="aerosense_fast_campus.plan"'})


@app.get("/api/events")
def api_events(limit: int = 200):
    return {"events": S.events.recent(min(int(limit), 1000)), "stats": S.events.stats()}


@app.post("/api/operator-action")
async def api_operator_action(request: Request):
    body = await request.json()
    action = str(body.get("action", ""))[:120]
    ev = S.events.add({"kind": "OPERATOR_ACTION", "level": 0, "message": f"Operator: {action}"},
                      S.tel.pos, source="operator")
    S.hub.broadcast({"type": "event", "event": ev})
    return {"ok": True}


# ---------- sensor control API ----------

VALID_SENSORS = ("radar", "lidar", "audio", "camera")


@app.get("/api/sensors/status")
def api_sensors_status():
    return {"sensors": dict(S.sensor_enabled)}


@app.post("/api/sensors/toggle")
async def api_sensors_toggle(request: Request):
    body = await request.json()
    sensor = str(body.get("sensor", ""))
    if sensor not in VALID_SENSORS:
        return JSONResponse({"error": f"unknown sensor {sensor!r}"}, status_code=400)
    enabled = bool(body.get("enabled", not S.sensor_enabled.get(sensor, True)))
    S.sensor_enabled[sensor] = enabled
    ev = S.events.add(
        {"kind": "SENSOR_CONTROL", "level": 0,
         "message": f"Sensor {sensor} {'started' if enabled else 'stopped'} by operator"},
        source="operator")
    S.hub.broadcast({"type": "event", "event": ev})
    S.hub.broadcast({"type": "sensor_state", "states": dict(S.sensor_enabled)})
    return {"ok": True, "sensor": sensor, "enabled": enabled}


def _handle_sensor_toggle(sensor: str, enabled: bool | None):
    if sensor not in VALID_SENSORS:
        return
    if enabled is None:
        enabled = not S.sensor_enabled.get(sensor, True)
    S.sensor_enabled[sensor] = enabled
    ev = S.events.add(
        {"kind": "SENSOR_CONTROL", "level": 0,
         "message": f"Sensor {sensor} {'started' if enabled else 'stopped'} by operator"},
        source="operator")
    S.hub.broadcast({"type": "event", "event": ev})
    S.hub.broadcast({"type": "sensor_state", "states": dict(S.sensor_enabled)})


# ---------- mission upload ----------

def _handle_mission_upload(cmd: dict, state: "State"):
    """Handle .plan file uploaded from dashboard — validate against no-fly zones."""
    try:
        plan_data = cmd.get("plan")
        if not plan_data:
            state.hub.broadcast({"type": "mission_error", "error": "No plan data received"})
            return
        parsed = parse_plan(plan_data)
        waypoints = parsed.get("waypoints", [])
        if not waypoints:
            state.hub.broadcast({"type": "mission_error", "error": "No waypoints found in plan"})
            return

        # Check waypoints against no-fly (critical) zones
        violations = []
        for i, wp in enumerate(waypoints):
            for z in state.zones:
                if z.kind == "critical":
                    if geo.point_in_polygon(wp["lat"], wp["lon"], z.polygon):
                        if z.min_alt <= wp.get("alt", 0) <= z.max_alt:
                            violations.append({"waypoint": i + 1, "zone": z.name,
                                               "lat": wp["lat"], "lon": wp["lon"],
                                               "alt": wp.get("alt", 0)})
        if violations:
            state.hub.broadcast({"type": "mission_error",
                                 "error": f"Mission rejected: {len(violations)} waypoint(s) in NO-FLY zone",
                                 "violations": violations})
            return

        # Save mission and broadcast
        MISSION_FILE.write_text(json.dumps(plan_data, indent=2), encoding="utf-8")
        state.hub.broadcast({"type": "mission_updated", "mission": parsed})
        state.events.add({"kind": "MISSION_UPLOAD", "level": 0,
                          "message": f"Mission uploaded — {len(waypoints)} waypoints"}, source="operator")
    except Exception as e:
        state.hub.broadcast({"type": "mission_error", "error": str(e)})


# ---------- WebSocket ----------

@app.websocket("/ws")
async def stream(websocket: WebSocket):
    await websocket.accept()
    q: asyncio.Queue = asyncio.Queue(maxsize=60)
    await websocket.send_text(json.dumps({
        "type": "hello",
        "site": S.site,
        "zones": [z.to_api() for z in S.zones],
        "mission": S.mission(),
        "track": S.replay._track[-300:],
        "sensor_track": [],
        "events": S.events.recent(100),
        "sensor_states": dict(S.sensor_enabled),
        "data_mode": S.data_mode,
        "replay_status": S.replay.status(),
    }))
    S.hub.clients.add(q)
    print(f"Dashboard connected ({len(S.hub.clients)} total).")

    async def writer():
        while True:
            await websocket.send_text(await q.get())

    async def reader():
        while True:
            raw = await websocket.receive_text()
            try:
                cmd = json.loads(raw)
            except (json.JSONDecodeError, TypeError):
                continue
            ctype = cmd.get("type", "")
            if ctype == "sensor_toggle":
                sensor = str(cmd.get("sensor", ""))
                enabled = cmd.get("enabled")
                _handle_sensor_toggle(sensor, enabled if isinstance(enabled, bool) else None)
            elif ctype == "replay_start":
                if S.replay.loaded:
                    if S.selected_route: S.sim.paused.clear()
                    else: S.replay.start()
                    S.hub.broadcast({"type": "replay_started"})
                    S.events.add({"kind": "REPLAY_START", "level": 0,
                                  "message": f"Replay started — {len(S.replay.ticks)} ticks"}, source="system")
            elif ctype == "replay_stop":
                if S.selected_route: S.sim.paused.set()
                else: S.replay.stop()
                S.hub.broadcast({"type": "replay_stopped"})
                S.events.add({"kind": "REPLAY_STOP", "level": 0, "message": "Replay stopped"}, source="system")
            elif ctype == "replay_loop":
                S.replay.looping = bool(cmd.get("loop", not S.replay.looping))
            elif ctype == "replay_restart":
                if S.replay.loaded:
                    if S.selected_route: await select_route(S.selected_route)
                    else: S.replay.start()
                    S.hub.broadcast({"type": "replay_started"})
            elif ctype == "upload_mission":
                _handle_mission_upload(cmd, S)

    tasks = [asyncio.create_task(writer()), asyncio.create_task(reader())]
    try:
        done, _ = await asyncio.wait(tasks, return_when=asyncio.FIRST_COMPLETED)
        for t in done:
            if not t.cancelled() and t.exception() and \
                    not isinstance(t.exception(), (WebSocketDisconnect, RuntimeError, OSError)):
                print("WebSocket error:", repr(t.exception()))
    finally:
        for t in tasks:
            t.cancel()
        S.hub.clients.discard(q)
        print("Dashboard disconnected.")


if __name__ == "__main__":
    import uvicorn

    ap = argparse.ArgumentParser(description="AeroSense server")
    ap.add_argument("--sim", action="store_true", help="also run the built-in virtual drone")
    ap.add_argument("--sim-also-to", action="append", default=[],
                    help="extra host:port for the virtual drone")
    ap.add_argument("--mavlink-port", type=int, default=MAVLINK_PORT)
    ap.add_argument("--port", type=int, default=8000)
    args = ap.parse_args()

    RUN_SIM = args.sim or RUN_SIM
    SIM_EXTRA_TARGETS[:] = args.sim_also_to
    MAVLINK_PORT = args.mavlink_port

    uvicorn.run(app, host="0.0.0.0", port=args.port, log_level="warning")
