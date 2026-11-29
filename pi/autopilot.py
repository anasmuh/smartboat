"""The boat's brain: manual / autonomous modes, alerts, GPS safety and trash-bin logic."""
import math
import threading
import time
from collections import deque

import config


def haversine_m(lat1, lon1, lat2, lon2):
    r = 6371000.0
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dp, dl = p2 - p1, math.radians(lon2 - lon1)
    a = math.sin(dp / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2) ** 2
    return 2 * r * math.asin(math.sqrt(a))


def bearing_deg(lat1, lon1, lat2, lon2):
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dl = math.radians(lon2 - lon1)
    y = math.sin(dl) * math.cos(p2)
    x = math.cos(p1) * math.sin(p2) - math.sin(p1) * math.cos(p2) * math.cos(dl)
    return (math.degrees(math.atan2(y, x)) + 360) % 360


class Autopilot:
    def __init__(self, esp, gps, detector, notify=None):
        self.esp, self.gps, self.detector = esp, gps, detector
        self.notify = notify or (lambda text: None)

        self.mode = "manual"          # "manual" | "auto"
        self.state = "IDLE"
        self.cmd = "S"
        self.collector = False
        self.speed = config.DEFAULT_SPEED
        self.manual_cmd, self.manual_ts = "S", 0.0
        self.collector_manual = False

        self.home = None              # (lat, lon)
        self.dist_home = None
        self.bin_pct = None
        self.bin_full = False

        self.alerts = {}              # key -> {"level", "text", "ts"}
        self.log = deque(maxlen=60)
        self.track = deque(maxlen=400)
        self._last_human = 0.0
        self._patrol_phase, self._patrol_t0 = "fwd", time.time()
        self._last_speed_tx = 0.0

    # ---------- commands from the dashboard ----------
    def set_mode(self, mode):
        if mode in ("manual", "auto"):
            if mode != self.mode:
                self._log("info", f"Mode changed to {mode.upper()}")
            self.mode = mode
            self.manual_cmd, self.manual_ts = "S", 0.0

    def manual_drive(self, cmd):
        if cmd in ("F", "B", "L", "R", "S"):
            self.manual_cmd, self.manual_ts = cmd, time.time()

    def set_speed(self, v):
        self.speed = max(0, min(255, int(v)))

    def set_collector(self, on):
        self.collector_manual = bool(on)

    def set_home_here(self):
        g = self.gps.get()
        if g["fix"]:
            self.home = (g["lat"], g["lon"])
            self._log("info", "Home position set")
            return True
        return False

    # ---------- alerts ----------
    def _log(self, level, text):
        self.log.appendleft({"ts": time.strftime("%H:%M:%S"), "level": level, "text": text})

    def _raise(self, key, level, text):
        if key in self.alerts:
            return
        self.alerts[key] = {"level": level, "text": text, "ts": time.strftime("%H:%M:%S")}
        self._log(level, text)
        if level == "danger":
            self.notify("SmartBoat: " + text)

    def _clear(self, key, note=None):
        if self.alerts.pop(key, None) and note:
            self._log("info", note)

    # ---------- decision making ----------
    def _go_home(self, g):
        """Drive toward home using GPS course-over-ground (no compass, so it needs to be moving)."""
        d = haversine_m(g["lat"], g["lon"], *self.home)
        if d <= config.HOME_RADIUS_M:
            return "S", "ARRIVED HOME"
        if g["speed"] < config.MOVING_SPEED_MS or g["course"] is None:
            return "F", "RETURN HOME (finding heading)"
        want = bearing_deg(g["lat"], g["lon"], *self.home)
        diff = (want - g["course"] + 540) % 360 - 180   # +ve -> target is to the right
        if abs(diff) < 20:
            return "F", "RETURN HOME"
        return ("R" if diff > 0 else "L"), "RETURN HOME (turning)"

    def _decide_auto(self, dets, g):
        """Returns (cmd, collector_on, state). Highest priority first."""
        if any(d["cat"] == "human" for d in dets):
            return "S", False, "HUMAN NEARBY - STOPPED"

        going_home = (self.bin_full and config.RETURN_HOME_WHEN_FULL) or "geofence" in self.alerts
        if going_home:
            if self.home and g["fix"]:
                cmd, state = self._go_home(g)
                return cmd, False, state
            return "S", False, "BIN FULL / OUT OF RANGE - WAITING (no GPS)"
        if self.bin_full:
            return "S", False, "BIN FULL - WAITING"

        boats = [d for d in dets if d["cat"] == "boat" and d["area"] >= config.BOAT_AVOID_AREA]
        if boats:
            b = max(boats, key=lambda d: d["area"])
            return ("R" if b["cx"] < 0.5 else "L"), False, "AVOIDING BOAT"

        plastics = [d for d in dets if d["cat"] == "plastic"]
        if plastics:
            p = max(plastics, key=lambda d: d["area"])
            err = p["cx"] - 0.5
            if abs(err) <= config.STEER_DEADBAND:
                return "F", True, "COLLECTING PLASTIC"
            return ("R" if err > 0 else "L"), True, "APPROACHING PLASTIC"

        # nothing seen: simple search pattern
        now = time.time()
        limit = config.PATROL_FWD_S if self._patrol_phase == "fwd" else config.PATROL_TURN_S
        if now - self._patrol_t0 > limit:
            self._patrol_phase = "turn" if self._patrol_phase == "fwd" else "fwd"
            self._patrol_t0 = now
        return ("F" if self._patrol_phase == "fwd" else "R"), False, "SEARCHING"

    # ---------- one control tick ----------
    def step(self):
        dets = self.detector.get_detections()
        g = self.gps.get()
        now = time.time()

        # trash bin level (with hysteresis)
        self.bin_pct = self.esp.telemetry.get("bin")
        if self.bin_pct is not None:
            if self.bin_pct >= config.BIN_FULL_PCT and not self.bin_full:
                self.bin_full = True
                self._raise("bin", "danger", f"Trash bin is FULL ({self.bin_pct}%) - empty it!")
            elif self.bin_pct <= config.BIN_CLEAR_PCT and self.bin_full:
                self.bin_full = False
                self._clear("bin", "Trash bin emptied")

        # human alert (held a couple of seconds so it doesn't flicker)
        if any(d["cat"] == "human" for d in dets):
            self._last_human = now
            self._raise("human", "danger", "Human detected near the boat - keep clear!")
        elif "human" in self.alerts and now - self._last_human > config.HUMAN_HOLD_S:
            self._clear("human", "Human no longer in view")

        # link / sensor health
        if not self.esp.alive:
            self._raise("esp", "warn", "Motor controller (ESP32) not responding")
        else:
            self._clear("esp")
        if not g["fix"]:
            self._raise("gps", "warn", "No GPS fix")
        else:
            self._clear("gps")

        # GPS: home, track, geofence
        self.dist_home = None
        if g["fix"]:
            if self.home is None:
                self.home = (g["lat"], g["lon"])
                self._log("info", "Home set at first GPS fix")
            self.dist_home = haversine_m(g["lat"], g["lon"], *self.home)
            if not self.track or haversine_m(g["lat"], g["lon"], *self.track[-1]) > 2.0:
                self.track.append((g["lat"], g["lon"]))
            if self.dist_home > config.GEOFENCE_M:
                self._raise("geofence", "danger", f"Boat is {int(self.dist_home)} m from home - outside safe zone")
            elif self.dist_home < config.GEOFENCE_M * 0.8:
                self._clear("geofence", "Back inside the safe zone")

        # choose the action
        humans = any(d["cat"] == "human" for d in dets)
        if self.mode == "manual":
            fresh = (now - self.manual_ts) < 0.6
            cmd = self.manual_cmd if fresh else "S"
            col = self.collector_manual and not humans
            state = "MANUAL" if cmd == "S" else f"MANUAL ({cmd})"
        else:
            cmd, col, state = self._decide_auto(dets, g)

        self.cmd, self.collector, self.state = cmd, col, state

        # always send (this is also the heartbeat the ESP32 failsafe listens for)
        if now - self._last_speed_tx > 2.0:
            self.esp.send(f"V{self.speed}")
            self._last_speed_tx = now
        self.esp.send(cmd)
        self.esp.send("C1" if col else "C0")

    def start(self):
        def loop():
            while True:
                try:
                    self.step()
                except Exception as e:
                    self._log("warn", f"autopilot error: {e}")
                time.sleep(0.2)
        threading.Thread(target=loop, daemon=True).start()

    # ---------- for the dashboard ----------
    def snapshot(self):
        g = self.gps.get()
        dets = self.detector.get_detections()
        counts = {"plastic": 0, "human": 0, "boat": 0}
        for d in dets:
            counts[d["cat"]] = counts.get(d["cat"], 0) + 1
        return {
            "mode": self.mode, "state": self.state, "cmd": self.cmd,
            "collector": self.collector, "speed": self.speed,
            "bin_pct": self.bin_pct, "bin_full": self.bin_full,
            "esp_ok": self.esp.alive, "fps": round(self.detector.fps, 1),
            "detector_backend": self.detector.backend, "detector_error": self.detector.error,
            "gps": {"fix": g["fix"], "lat": g["lat"], "lon": g["lon"], "sats": g["sats"],
                    "speed": round(g["speed"], 1), "course": g["course"]},
            "home": self.home,
            "dist_home": None if self.dist_home is None else round(self.dist_home, 1),
            "track": list(self.track),
            "counts": counts,
            "alerts": [{"key": k, **v} for k, v in self.alerts.items()],
            "log": list(self.log)[:25],
        }
