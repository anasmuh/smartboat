"""SmartBoat - run this on the Raspberry Pi:  python3 app.py"""
import threading
import time

from flask import Flask, Response, jsonify, render_template, request

import config
from autopilot import Autopilot
from detector import Detector
from hardware import ESPLink, GPSReader


def notify(text):
    """Optional Telegram push so you get the 'bin full' message on your phone."""
    if not (config.TELEGRAM_TOKEN and config.TELEGRAM_CHAT_ID):
        return

    def _send():
        try:
            import requests
            requests.post(
                f"https://api.telegram.org/bot{config.TELEGRAM_TOKEN}/sendMessage",
                data={"chat_id": config.TELEGRAM_CHAT_ID, "text": text}, timeout=5)
        except Exception:
            pass
    threading.Thread(target=_send, daemon=True).start()


esp, gps, detector = ESPLink(), GPSReader(), Detector()
pilot = Autopilot(esp, gps, detector, notify)

app = Flask(__name__)


@app.route("/")
def index():
    return render_template("index.html")


@app.route("/video")
def video():
    def gen():
        last = None
        while True:
            jpg = detector.get_jpeg()
            if jpg is not None and jpg is not last:
                last = jpg
                yield b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + jpg + b"\r\n"
            time.sleep(0.05)
    return Response(gen(), mimetype="multipart/x-mixed-replace; boundary=frame")


@app.route("/api/status")
def status():
    return jsonify(pilot.snapshot())


@app.route("/api/mode", methods=["POST"])
def mode():
    pilot.set_mode((request.get_json(silent=True) or {}).get("mode"))
    return jsonify(ok=True, mode=pilot.mode)


@app.route("/api/drive", methods=["POST"])
def drive():
    pilot.manual_drive((request.get_json(silent=True) or {}).get("cmd"))
    return jsonify(ok=True)


@app.route("/api/speed", methods=["POST"])
def speed():
    try:
        pilot.set_speed((request.get_json(silent=True) or {}).get("value", config.DEFAULT_SPEED))
    except (TypeError, ValueError):
        return jsonify(ok=False), 400
    return jsonify(ok=True, speed=pilot.speed)


@app.route("/api/collector", methods=["POST"])
def collector():
    pilot.set_collector((request.get_json(silent=True) or {}).get("on"))
    return jsonify(ok=True)


@app.route("/api/home", methods=["POST"])
def home():
    return jsonify(ok=pilot.set_home_here())


if __name__ == "__main__":
    esp.start()
    gps.start()
    detector.start()
    pilot.start()
    app.run(host=config.HOST, port=config.PORT, threaded=True)
