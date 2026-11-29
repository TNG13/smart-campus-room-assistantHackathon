# Smart Campus Room Assistant

**Team:** Nikita Tokarev, Sofiia Dashevska, Pavel Vorobev  
**Challenge:** Infineon Challenge — Smart Campus Room Assistant

## Overview

Shared university study rooms suffer from three recurring problems: **blind room search**, **ghost bookings** (rooms booked online but left empty), and **forgotten belongings**.

**Smart Campus Room Assistant** is an autonomous edge IoT system that solves all three end-to-end:
- **Real-Time Occupancy & Door Indicator:** Dual ultrasonic sensors (`2× HC-SR04`) in the doorway track entries and exits bidirectionally, updating a two-color door LED and a live web dashboard.
- **Time-Slot Booking & Ghost-Booking Prevention:** Students book 15-minute time slots online (scaled to **15-second slots** for the hackathon demo, selectable across 16 upcoming slots for up to 8 consecutive slots / 120 s). Unclaimed bookings auto-cancel after 15 minutes (**15 s** in demo). Stepping out briefly triggers an **`AWAY`** grace timer (**20 s** in demo / 15 min in production) before releasing the room.
- **Privacy-First Lost & Found Vision:** The on-board camera is strictly disabled while `people > 0`. Only when the room becomes empty and the grace period expires does the MCU scan the desk locally using a **32×24 RGB + edge gradient grid (768 zones)** with a **3-frame averaged baseline** and **BFS cluster filtering (≥ 5 connected zones)** to detect items as small as a smartphone. A JPEG snapshot is pushed to the dashboard, and pressing the Lost & Found box trigger notifies the previous owner and resets the room to `FREE`.

## Platform & Hardware Mapping

Because Infineon PSOC™ Edge E84 Live Lab slots were fully booked during the hackathon, the prototype was implemented on the organizer-approved **Seeed Studio XIAO ESP32-S3 Sense** (OV2640 camera + Wi-Fi) in the **Velxio** online simulator.

The firmware architecture is directly portable to the **Infineon PSOC™ Edge E84 Evaluation Kit**:
- `2× HC-SR04` → **Infineon XENSIV™ BGT60TR13C 60 GHz Radar** (stationary presence detection)
- `Lost&Found` trigger button → On-board **Bosch BMM350 Magnetometer** + **BMI270 6-axis IMU**
- `ntfy.sh` transport → Campus **MQTT over TLS** + University Booking API / SSO

## Files Included

- `hackathon.vlx` — Ready-to-run Velxio project file containing the pre-wired circuit (XIAO ESP32-S3 Sense, `2× HC-SR04`, Red/Green status LEDs with 220 Ω resistors, `CAL` and `Lost&Found` pushbuttons) and embedded `sketch.ino` firmware.
- `Hackathon3.0.html` — Standalone live web dashboard (no backend required; uses Server-Sent Events and HTTP POST via `ntfy.sh`).
- sketch.ino — Standalone firmware source code (also embedded inside hackathon.vlx)

## Pre-Wired Circuit Reference (Included in `.vlx`)

| Component | Pin | XIAO ESP32-S3 Sense | Function |
|---|---|---|---|
| **Red LED** | Anode (`+`) / Cathode (`-`) | `D0 (GPIO 1)` *(via 220 Ω)* / `GND` | `OCCUPIED` / `AWAY` (blinking) / `RESERVED` (+ Green) |
| **Green LED** | Anode (`+`) / Cathode (`-`) | `D1 (GPIO 2)` *(via 220 Ω)* / `GND` | `FREE` |
| **HC-SR04 #1 (Outer)** | `VCC` / `GND` / `TRIG` / `ECHO` | `5V` / `GND` / `D2 (GPIO 3)` / `D3 (GPIO 4)` | Outer doorway beam (`#1 → #2` = entry `+1`) |
| **HC-SR04 #2 (Inner)** | `VCC` / `GND` / `TRIG` / `ECHO` | `5V` / `GND` / `D4 (GPIO 5)` / `D5 (GPIO 6)` | Inner doorway beam (`#2 → #1` = exit `-1`) |
| **Pushbutton `CAL` (Red)** | Terminals | `D9 (GPIO 8)` / `GND` | Calibrate empty-desk baseline |
| **Pushbutton `Lost&Found` (Green)** | Terminals | `D10 (GPIO 9)` / `GND` | Lost & Found box drop trigger |

*(The OV2640 camera and onboard status LED `GPIO 21` are integrated into the XIAO ESP32-S3 Sense.)*

## Room State Machine

| State | Door Lamp | Behavior |
|---|---|---|
| `FREE` | Solid Green | 0 people, no active slot; available for booking |
| `RESERVED` | Solid Amber (Red + Green) | Slot started; runs 15 s (15 min) no-show countdown |
| `OCCUPIED` | Solid Red | ≥ 1 person inside; camera disabled for privacy |
| `AWAY` | Blinking Red | 0 people during active slot; holds booking for 20 s (15 min) |
| `LOST_ITEM` | Blinking Amber/Green | 0 people + object detected on desk; photo pushed to dashboard |

## How to Run

> **Important:** Make sure the Velxio simulation is running on **only one computer at a time**. Running multiple simulator instances simultaneously on the same `ntfy.sh` topics will cause an unstable connection and conflicting room states.

1. **Open the Simulator:** Go to [Velxio XIAO ESP32-S3 Sense Simulator](https://velxio.dev/xiao-esp32s3-sense-simulator/).
2. **Import the `.vlx` Project:** Load `hackathon-1.vlx` into Velxio. The complete circuit (with both `HC-SR04` sensors initialized above `80 cm`) and `sketch.ino` firmware are already included and wired.
3. **Start & Enable Camera:** Run the simulation, enable the **Camera** feed in Velxio, open the Serial Monitor (`115200` baud), and wait for `[WEB] Command stream READY!`.
4. **Launch the Dashboard:** Open `Hackathon3.0.html` in any browser. It automatically connects to the board's live stream (`ntfy.sh/smart_room_101_demo`) and synchronizes the board's clock to your local time.

### Quick Demo Walkthrough

1. **Calibrate Empty Desk:** Point the camera at a clean surface and press the red **`CAL`** button (`D9`) in Velxio (or type `cal` in the Serial Monitor).
2. **Online Booking & No-Show Auto-Cancel:** In `Hackathon3.0.html`, enter a name, pick a time slot on the 16-slot timeline (duration 15–120 s), and click **Book Slot**. Wait 15 s without entering to see automatic cancellation.
3. **Entry & Occupancy:** Book an active slot, then either slide `HC-SR04 #1 → #2` below `80 cm` (and back above `80 cm`) or click **Simulate Walk IN** on the dashboard. The room switches to `OCCUPIED`.
4. **Away Grace Hold & Forgotten Item:** Place an object (e.g., a phone) in front of the camera and click **Simulate Walk OUT** (or trigger `#2 → #1`). The room enters `AWAY` (20 s grace timer). When the timer expires, the camera scans the desk, switches to `LOST_ITEM`, and displays the JPEG snapshot on the dashboard.
5. **Lost & Found Recovery:** Remove the object and press the green **`Lost&Found`** button (`D10`, or type `box` in Serial) to notify the owner and reset the room to `FREE`.

### Serial Monitor Backup Commands (`115200` baud)
`book` | `in` | `out` | `cal` | `box` | `status`

> **Production Note:** To switch from accelerated demo timings to real 15-minute intervals, update `SLOT_DURATION_SEC`, `NO_SHOW_TIMEOUT_SEC`, and `AWAY_GRACE_TIMEOUT_SEC` in `sketch.ino` from `15`/`20` to `900`.