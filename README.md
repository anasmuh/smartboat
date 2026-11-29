# SmartBoat

AI-assisted trash-collecting, rescue-aware prototype boat: a Raspberry Pi 3 handles camera vision, GPS and a web dashboard while an ESP32 drives the motors and enforces a 1-second safety failsafe.

![SmartBoat prototype: full boat with LEDs, camera mast and the dashboard in the background](photos/boat-overview.jpg)

![First water test: the boat floating and moving at night, LEDs on and a visible wake](photos/water-test-2.jpg)

## What it does

- Drives two DC thrusters with differential steering (forward, reverse, pivot turns) from a browser dashboard or an experimental camera-guided autopilot.
- Detects people, boats and plastic proxies (bottles/cups) on the camera feed with TensorFlow Lite, and reacts by priority: human detected beats everything else.
- Tracks position with a NEO-6M GPS, keeps a 150 m geofence, and can return to a stored home point when the bin is full or the boat leaves the geofence.
- Estimates collection-bin fill level with an HC-SR04 ultrasonic sensor and alerts at 90% full.
- Stops all motors automatically if the ESP32 stops receiving commands for 1 second.

![SmartBoat web dashboard with live camera feed and GPS panel](photos/dashboard.jpg)

## System architecture

The boat splits decision-making from actuation across two processors:

```
CAMERA (Pi cam / USB)      NEO-6M GPS (UART)
        \                       /
         \                     /
          RASPBERRY PI 3  ------ USB serial (115200 baud) ------>  ESP32 DEV MODULE
          vision, GPS,                                            commands, PWM,
          autopilot,                                              failsafe, telemetry
          Flask dashboard                                                |
                                                              L298N driver -> left/right thrusters
                                                              MOSFET -> collector motor
                                                              HC-SR04 -> bin fill level
```

- **Raspberry Pi 3 = brain.** Runs the Python/Flask dashboard, TensorFlow Lite object detection, GPS reader and autopilot logic. Sends compact serial commands: `F/B/L/R/S` for direction, `V0-255` for speed, `C1/C0` for the collector.
- **ESP32 = control and safety.** Parses commands, drives the thrusters through an L298N H-bridge with 8-bit PWM (1 kHz) on the enable pins, switches the 12 V collector motor via a logic-level N-MOSFET, reads the bin sensor, and sends telemetry (`T,percent`) back twice per second.
- A phone or laptop joins the Pi's Wi-Fi hotspot and opens the dashboard at `http://<pi-ip>:5000`. No internet needed on the water.

## Components

| Component | Role |
|---|---|
| Raspberry Pi 3 | Dashboard, detection, GPS, autopilot, coordination |
| Camera module or USB webcam | Detection input (Picamera2 or USB, chosen in config) |
| ESP32 Dev Module | Motor/sensor control, telemetry, 1 s timeout failsafe |
| L298N dual H-bridge | Drives left/right thrusters with direction + PWM speed |
| 2x DC thrusters | Differential steering |
| Collector DC motor + N-MOSFET | Separate motor supply, low-side switched, flyback diode across motor |
| HC-SR04 ultrasonic sensor | Bin fill level (ECHO goes through a 1k/2k divider into GPIO19 - never feed 5 V ECHO straight into the ESP32) |
| NEO-6M GPS | Position, speed, course (needs sky view) |
| Battery + separate regulated 5 V Pi supply | Motor side and logic side share a common ground only |
| Phone or laptop | Runs the browser dashboard |

## Software overview

| File | What it does |
|---|---|
| `pi/app.py` | Flask server and background workers (ESP32 link, GPS, camera, autopilot); serves video and JSON/API endpoints |
| `pi/autopilot.py` | Manual/auto modes, detection priorities, geofence/home, bin alerts, command and status snapshots |
| `pi/detector.py` | Frame capture, TensorFlow Lite detection (or a color-test backend), overlays |
| `pi/hardware.py` | USB serial interface to the ESP32 and NMEA GPS reader |
| `pi/config.py` | Ports, camera choice, detection confidence/categories, patrol, geofence and thresholds |
| `pi/templates/index.html` | Browser dashboard (camera, telemetry, alerts, drive pad) |
| `esp32/boat_controller/boat_controller.ino` | PWM thruster control, collector switching, bin estimate, serial command parsing, timeout failsafe |

## Autonomy priorities

In auto mode the controller checks conditions in priority order. Higher priority wins over collection behavior.

| Priority | Condition | Behavior |
|---|---|---|
| 1 | Human detected | Stop thrusters, collector off (alert held briefly to reduce flicker) |
| 2 | Bin full or outside geofence | Attempt return-home if a home point and GPS fix exist, else stop/wait |
| 3 | Bin full | Stop and wait if return-home is disabled |
| 4 | Nearby boat detected | Turn away |
| 5 | Plastic proxy detected | Steer toward it, collect when centered |
| 6 | No relevant detection | Timed search pattern: forward, then turn |

## Communication failsafe

Every serial command from the Pi refreshes a timer on the ESP32. If no command arrives for **1,000 ms**, the ESP32 sets thruster PWM to zero and turns the collector off. This is a controller timeout: it covers a crashed Pi or a dropped serial link, not hardware failures like a shorted transistor or water ingress.

## Setup outline

1. Flash `esp32/boat_controller/boat_controller.ino` to the ESP32 (Arduino IDE, ESP32 Dev Module). Keep thrusters disconnected for the first software test.
2. Wire the GPS to the Pi's UART (GPS TX to Pi RXD, GPIO15/pin 10), enable hardware serial and disable the serial login shell, then reboot.
3. Attach the camera with the Pi powered off; select `picamera` or `usb` in `pi/config.py`.
4. Install the Python dependencies on the Pi (`pip install -r pi/requirements.txt`) and add the TFLite model files, or set `DETECT_BACKEND = "color"` for a tabletop test without model weights.
5. Connect the ESP32 to the Pi over USB, set the serial port in `pi/config.py`, run `python3 app.py`, and open `http://<pi-ip>:5000` from a device on the same network.
6. Bench-test camera, manual drive, collector, bin sensor, GPS and the failsafe before installing propellers or going near water.

## Photos and demo

![Front collection rake and conveyor mechanism](photos/collection-rake.jpg)

![Electronics: ESP32-CAM, motor driver, GPS module and Raspberry Pi 3](photos/electronics.jpg)

![Dashboard detail: ESP32 online status and trash bin level](photos/dashboard-status.jpg)

![Water test: night run with LEDs on](photos/water-test-1.jpg)

## Limitations (honest notes)

- The stock COCO detector has no "plastic litter" class; bottles and cups are used as plastic stand-ins. That demonstrates the control loop, but real litter recognition needs a custom-trained detector.
- Camera detections can miss people or objects, and HC-SR04/camera readings degrade outdoors (splash, sunlight, vibration).
- Return-home uses GPS course over ground (no compass), so it only works while moving above ~0.5 m/s.
- The 1 s failsafe covers missing commands, not electrical or mechanical failures.
- This is an educational prototype, **not a certified rescue or autonomous vessel**. Propellers come off for bench tests; water tests use a tether, guards and an immediate battery disconnect.
