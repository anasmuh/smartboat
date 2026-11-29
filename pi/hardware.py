"""Serial links: ESP32 (motors + bin sensor) and the GPS module."""
import threading
import time

import config


class ESPLink:
    """Sends commands to the ESP32 and reads its bin-level telemetry."""

    def __init__(self):
        self.ser = None
        self.lock = threading.Lock()
        self.telemetry = {}
        self.last_rx = 0.0

    def start(self):
        threading.Thread(target=self._loop, daemon=True).start()

    @property
    def alive(self):
        return self.ser is not None and (time.time() - self.last_rx) < 3.0

    def _close(self):
        try:
            if self.ser:
                self.ser.close()
        except Exception:
            pass
        self.ser = None

    def _loop(self):
        import serial
        while True:
            if self.ser is None:
                try:
                    self.ser = serial.Serial(config.ESP_PORT, config.ESP_BAUD, timeout=1)
                    time.sleep(2)  # the ESP32 resets when the port opens
                except Exception:
                    self.ser = None
                    time.sleep(2)
                    continue
            try:
                line = self.ser.readline().decode(errors="ignore").strip()
                if line.startswith("T,"):
                    pct = int(line.split(",")[1])
                    self.telemetry = {"bin": None if pct < 0 else pct}
                    self.last_rx = time.time()
            except Exception:
                self._close()

    def send(self, text):
        with self.lock:
            if self.ser is None:
                return False
            try:
                self.ser.write((text + "\n").encode())
                return True
            except Exception:
                self._close()
                return False


class GPSReader:
    """Reads NMEA sentences from a NEO-6M style module."""

    def __init__(self):
        self.state = {"fix": False, "lat": None, "lon": None, "sats": 0,
                      "speed": 0.0, "course": None, "ts": 0.0}

    def start(self):
        threading.Thread(target=self._loop, daemon=True).start()

    def get(self):
        s = dict(self.state)
        if time.time() - s["ts"] > 5.0:  # stale data is not a fix
            s["fix"] = False
        return s

    def _loop(self):
        import serial
        import pynmea2
        ser = None
        while True:
            if ser is None:
                try:
                    ser = serial.Serial(config.GPS_PORT, config.GPS_BAUD, timeout=1)
                except Exception:
                    ser = None
                    time.sleep(3)
                    continue
            try:
                line = ser.readline().decode(errors="ignore").strip()
                if not line.startswith("$"):
                    continue
                msg = pynmea2.parse(line)
                if line[3:6] == "GGA":
                    self.state["fix"] = int(msg.gps_qual or 0) > 0
                    self.state["sats"] = int(msg.num_sats or 0)
                    if self.state["fix"]:
                        self.state["lat"] = msg.latitude
                        self.state["lon"] = msg.longitude
                    self.state["ts"] = time.time()
                elif line[3:6] == "RMC" and msg.status == "A":
                    self.state["speed"] = float(msg.spd_over_grnd or 0.0) * 0.514444
                    self.state["course"] = float(msg.true_course) if msg.true_course else None
            except pynmea2.ParseError:
                continue
            except Exception:
                try:
                    ser.close()
                except Exception:
                    pass
                ser = None
                time.sleep(2)
