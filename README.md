# Wi-Fi Controlled Quadcopter Flight Controller

An Arduino UNO Q hosts both halves of this Quad-X project. A Streamlit dashboard on the Linux side sends pilot inputs over Arduino Bridge. The STM32U585 reads the MPU6050, estimates attitude, runs the controller and drives four ESC outputs. An RF24 receiver can also write pilot inputs.

> [!WARNING]
> Experimental hardware project. Remove all propellers and isolate motor power before testing software. Closing the dashboard does **not** issue a stop command. The firmware has no timeout for dashboard commands.

[Arduino sketch](firmware/QuadX/QuadX.ino) · [Dashboard](dashboard/main.py) · [Interface check](tests/check_bridge.py)

## How commands reach the motors

```mermaid
flowchart LR
    Browser[Browser] -->|Wi-Fi| UI[Streamlit on UNO Q]
    UI -->|Bridge| RC[RC inputs]
    Radio[RF24 receiver] --> RC
    RC --> Smooth[Deadband and slew limits]
    Smooth --> PID[Angle and rate control]
    IMU[MPU6050] --> Filter[Complementary filter] --> PID
    PID --> Mixer[Quad-X mixer] --> ESC[Four ESC outputs]
```

The sketch targets a 500 Hz control loop. Roll and pitch use angle targets, while yaw uses a rate target. The mixer combines corrections with throttle. The dashboard displays requested channel values and a static motor diagram. It does not measure motor speeds.

## Hardware map

Viewed from above, with the front at the top. Positions and rotation labels follow the sketch.

| Position | Left | Right |
| --- | --- | --- |
| Front | M1 · D9 · clockwise | M2 · D3 · counterclockwise |
| Rear | M4 · D6 · counterclockwise | M3 · D5 · clockwise |

| Device | Sketch configuration |
| --- | --- |
| MPU6050 | I²C via Wire, address `0x68` |
| RF24 receiver | SPI, CE on D8, CSN on D10, channel 108, pipe `QDRN1` |
| ESC signals | 12-bit analogWrite, assumed 2,000 µs period, 1,000 µs stop command, 1,100 µs armed idle |
| Serial log | 115200 baud |

The PWM conversion assumes 500 Hz. The sketch sets resolution but does not explicitly set the PWM frequency. Verify timing on each output with motor power isolated. The control loop frequency alone does not establish the PWM period.

## Run the dashboard on the UNO Q

This repository contains the two source files and supporting checks. It requires a configured UNO Q runtime with Arduino Bridge. It does not include an App Lab project manifest or a radio transmitter sketch.

1. With motor power disconnected, open [QuadX.ino](firmware/QuadX/QuadX.ino) in an Arduino environment configured for the UNO Q. Make Arduino_RouterBridge and RF24 available along with the core Wire and SPI libraries. RF24 is included unconditionally, even for dashboard-only use.
2. Compile and upload the sketch. Keep the IMU still and level. Watch the serial log for initialization errors. Normal calibration collects 1,500 samples, with a 1,000-sample fallback.
3. On the Linux side, use a Python environment where `from arduino.app_utils import Bridge` works and the board's Bridge service is available. From the repository root run the following commands.

```sh
python -m pip install -r dashboard/requirements.txt
python -m streamlit run dashboard/main.py --server.address 127.0.0.1 --server.port 8501
```

4. Open `http://127.0.0.1:8501` on the board. For a laptop on Wi-Fi with SSH access, forward the port from the laptop using `ssh -N -L 8501:127.0.0.1:8501 USER@BOARD_IP` and open the same URL locally. Substitute your board login and address. The dashboard has no built-in access controls.
5. Check that the calibration page advances and the Bridge status is healthy. A failed armed-status query also returns false, so a disconnected dashboard can display **DISARMED**. Confirm the hardware state independently.

## Bridge reference

| Dashboard action | Firmware method | Behavior |
| --- | --- | --- |
| Calibration and armed state | `get_calibration_status`, `get_armed_status` | Boolean queries on page runs |
| Sliders and center | `set_control` | Roll, pitch, throttle, yaw in order, each clamped to 1000–2000. Center sends 1500, 1500, 1000, 1500. |
| Arm and disarm | `arm_controller`, `disarm_controller` | Queued requests. Arming checks calibration and throttle ≤ 1100. |
| Safe | `safe_controller` | Disarms, resets inputs and controller state, restores baseline gains and commands stop |
| Level | `level_controller` | Zeros the roll and pitch estimates and resets PID state. Does not recalibrate the IMU. |
| Experimental tuner | `pid_tuner_start`, `pid_tuner_stop`, `pid_tuner_save`, `pid_tuner_discard`, `pid_tuner_status` | Roll and pitch gain candidates. Save is session-only. Check serial output for acceptance. |

The sketch also exports `get_radio_status`, `get_radio_packet_count`, `get_radio_valid_packet_count` and `get_radio_age`. The dashboard does not query these methods.

## Known limitations

- **Input ownership** — Bridge and radio write the same channels. A radio packet can overwrite slider values. After a previously active radio link goes stale for over 300 ms, the firmware requests disarm if armed. This mechanism does not monitor browser connectivity.
- **Radio validation** — The receiver reads the magic, version and sequence fields without enforcing them before updating channels and the valid-packet counter.
- **Sensor loss** — After calibration, a failed MPU read returns from `updateIMU()` while the loop still calls `runController()` with the previous estimate.
- **Status freshness** — Slider callbacks send changes. The flight page has no continuous heartbeat. Command messages indicate a request was sent and do not confirm execution.

## Check the source interface

Run `python tests/check_bridge.py` with Python 3.11 from the repository root. The same check runs in GitHub Actions on pushes and pull requests. It compiles the Python source without importing board libraries, checks the dashboard's channel order and matches RPC names against sketch registrations. It does not build the sketch or test hardware, timing or flight performance.
