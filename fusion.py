"""Reference re-implementation of the deployed AeroSense fusion (fixed + online reliability),
ported 1:1 from training/fusion/AeroSense_v3_5_Fusion_final.ipynb (run_fusion). Pure numpy."""
import json, numpy as np

SENSORS4 = ["lidar", "radar", "camera", "audio"]
DT = 0.2

class DeployedFusion:
    def __init__(self, cfg: dict):
        t = cfg[cfg.get("deployment_protocol", "temporal")]
        self.st = t["stats"]; v = t["deployed"]
        self.classes = cfg["classes"]
        self.q, self.gate, self.lam, self.K = v["q"], v["gate"], v["lam"], v["K"]
        self.w = v["w"]; self.online = v["adaptive"]["online"]
        self.floor = cfg.get("rel_floor", 0.2); self.max_coast = cfg.get("max_coast", 10)
        self.M, self.N = cfg["confirm"]["M"], cfg["confirm"]["N"]
        self.logP = {s: np.log(np.array(self.st[s]["P"])) for s in SENSORS4}   # rows = true, cols = predicted
        I3, Z3 = np.eye(3), np.zeros((3, 3))
        self.F = np.block([[I3, DT * I3], [Z3, I3]]); self.H = np.hstack([I3, Z3])
        self.Q = self.q * np.block([[DT**4 / 4 * I3, DT**3 / 2 * I3], [DT**3 / 2 * I3, DT**2 * I3]])
        self.reset()

    def reset(self):
        """Call at the start of every flight (segment)."""
        self.x = self.P = None; self.coast = 0; self.prev_window = None
        self.nis = {s: 1.0 for s in SENSORS4}; self.agree = {s: 1.0 for s in SENSORS4}
        self.hist = []; self.hist_av = []; self.det_hist = []

    def step(self, window: int, pos: dict, pred: dict, det_for_confirm: bool) -> dict:
        """pos[s] = [x,y,z] or None (Leica metres); pred[s] = class index or -1.
        det_for_confirm = LiDAR has a position OR camera detected this tick."""
        I3 = np.eye(3); H = self.H
        if self.x is not None:
            for _ in range(max(1, int(window - self.prev_window))):
                self.x = self.F @ self.x; self.P = self.F @ self.P @ self.F.T + self.Q
        meas, used = [], {s: False for s in SENSORS4}
        for s in SENSORS4:
            sg0 = self.st[s]["sigma"]
            if sg0 is not None and pos.get(s) is not None:
                infl = max(1.0, self.nis[s]) if self.online else 1.0
                meas.append((sg0 * np.sqrt(infl), sg0, s, np.asarray(pos[s], float)))
        meas.sort(key=lambda m: m[0]); got = False
        for sg_eff, sg, s, z in meas:
            if self.x is None:
                self.x = np.r_[z, 0, 0, 0]; self.P = np.diag([sg**2] * 3 + [25.0] * 3); used[s] = got = True; continue
            S0 = H @ self.P @ H.T + sg**2 * I3; r = z - H @ self.x
            if self.online:
                self.nis[s] = self.lam * self.nis[s] + (1 - self.lam) * min(float(r @ np.linalg.solve(S0, r)) / 3.0, 25.0)
            S = H @ self.P @ H.T + sg_eff**2 * I3
            if r @ np.linalg.solve(S, r) < self.gate:
                Kg = self.P @ H.T @ np.linalg.inv(S); self.x = self.x + Kg @ r
                self.P = (np.eye(6) - Kg @ H) @ self.P; used[s] = got = True
            elif sg < 0.5 * np.sqrt(np.trace(self.P[:3, :3]) / 3):
                self.x = np.r_[z, 0, 0, 0]; self.P = np.diag([sg**2] * 3 + [25.0] * 3); used[s] = got = True
        self.coast = 0 if got else self.coast + 1
        if self.coast > self.max_coast: self.x = None
        self.prev_window = window
        # ---- drone type ----
        contrib = np.zeros(len(self.classes)); avail = False
        for s in SENSORS4:
            p = pred.get(s, -1)
            if p is not None and p >= 0 and self.w.get(s, 0) > 0:
                contrib += (self.agree[s] if self.online else 1.0) * self.w[s] * self.logP[s][:, p]; avail = True
        self.hist.append(contrib); self.hist_av.append(avail)
        self.hist, self.hist_av = self.hist[-self.K:], self.hist_av[-self.K:]
        fused_type, probs = None, None
        if any(self.hist_av):
            score = np.sum(self.hist, 0); k = int(np.argmax(score)); fused_type = self.classes[k]
            e = np.exp(score - score.max()); probs = dict(zip(self.classes, (e / e.sum()).round(4).tolist()))
            if self.online:
                for s in SENSORS4:
                    p = pred.get(s, -1)
                    if p is not None and p >= 0 and self.w.get(s, 0) > 0:
                        self.agree[s] = max(self.floor, self.lam * self.agree[s] + (1 - self.lam) * float(p == k))
        self.det_hist = (self.det_hist + [bool(det_for_confirm)])[-self.N:]
        return {
            "position": None if self.x is None else self.x[:3].round(3).tolist(),
            "velocity": None if self.x is None else self.x[3:].round(3).tolist(),
            "fused_type": fused_type, "class_probs": probs,
            "confirmed": sum(self.det_hist) >= self.M,
            "used": used,
            "reliability": {s: {"position": round(1.0 / max(1.0, self.nis[s]), 3), "type": round(self.agree[s], 3)} for s in SENSORS4},
        }
