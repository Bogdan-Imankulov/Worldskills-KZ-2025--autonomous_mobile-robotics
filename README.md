# WorldSkills 2025 — Mobile Robotics Robot

Robot code for the WorldSkills 2025 *Mobile Robotics* labyrinth task. The robot
navigates an arena with a Lidar/IMU/ultrasonic sensor suite, manipulates objects
with a servo claw + lift, and recognizes colored objects with an on‑board camera
pipeline (YOLO on a companion Raspberry Pi, plus a legacy OpenCV color detector).

Written in Java on the **WPILib 2020 / GradleRIO** command‑based framework,
targeting a **VMX‑pi** controller with a **Studica TitanQuad** motor board.

> 🇷🇺 Документация на русском: [README.ru.md](README.ru.md)

---

## Architecture at a glance

```
Main ──► Robot (TimedRobot, 80 ms loop) ──► RobotContainer
                                              ├─ subsystems (shared singletons)
                                              ├─ teleop command  = DrivePad
                                              └─ auto command    = Labyrinth
```

- **`Main`** — bootstraps the robot.
- **`Robot`** — `TimedRobot`; loads OpenCV native libs, registers dashboard data,
  schedules the teleop/autonomous commands, and runs the `CommandScheduler`.
- **`RobotContainer`** — holds the single shared instance of every subsystem
  (exposed as `public static` fields), the top‑level commands, and small static
  helpers (`sleepCommand`, `log`, `round2`).

### Subsystems (`frc.robot.subsystems`)

| Subsystem | Responsibility |
|---|---|
| `TitanQuadSubsystem` | 3‑wheel omni drive (wheels at triangle vertices) + lift motor. Tank‑style helpers and holonomic kinematics (`driveHolonomicPidRotation`). |
| `NavXSubsystem` | NavX/VMX IMU — yaw angle. |
| `LidarSubsystem` | Studica 2D Lidar — distance by angle. |
| `SensorsSubsystem` | 2× ultrasonic + 2× sharp IR with median/EMA filtering. |
| `ColorCameraSubsystem` | Primary vision: receives YOLO detections + video over UDP from the Raspberry Pi service. |
| `OpenCvSubsystem` + `utils/ColorObjectDetector` | Legacy on‑RoboRIO HSV color‑blob detection (toggled from the dashboard). |
| `ServoSubsystem` | Claw / lift / turn / extend / arm servos. |
| `DigitalInputOutputSubsystem` | Start button + status LED. |
| `ControlsSubsystem` | Dashboard control panel (toggles, servo jog, encoder reset, camera control). |

### Commands (`frc.robot.commands`)

- **`DrivePad`** (teleop) — holonomic driving from the left stick, D‑pad/bumper
  fine control, claw/lift cycling on the face buttons.
- **`Labyrinth`** (autonomous) — the competition routine, built from reusable
  driving primitives. It also exposes zone‑to‑zone segment factories.
- **`commands/autonomous/`** — the autonomous toolkit:
  - `StraightDrive` — the workhorse driver: hold heading by **navx** or distance by
    **lidar**, stop by **encoder** or **distance**, optional **S‑curve** ramp, optional
    **holonomic** motion (one class, many modes — see `enums/StraightDriveMode`).
  - `StandProud` — turn / align in place (by navx angle, encoder, side sensors, or time).
  - `ServoMovement`, `LiftMovement`, `DropBall`, `ResetEnc`, `ResetNavx`,
    `CalibrateNavx`, `TimerCommand`, `StopDrive`, `WaitTillButton`, `LogCommand`.

### Utilities & types

- `utils/PIDRegulator` — time‑based PID with dashboard tuning.
- `utils/GeometryUtils` — heading error from side distances.
- `utils/Logger` — throttled console logging.
- `utils/ObjectDetector` / `ColorObjectDetector` / `ObjectInfo` — HSV color detection.
- `enums/`, `exceptions/`, `gamepad/` (`OI`, `GamepadConstants`).

---

## Vision pipeline

Two independent vision paths:

1. **YOLO (primary)** — a Python service runs on a companion Raspberry Pi
   (`src/main/deploy/cfo_ncnn_nettables.py`, started by `yolo_vision.service`). It
   runs an NCNN‑quantized YOLO model and sends:
   - detection results over **UDP port 5801**,
   - JPEG video frames (fragmented) over **UDP port 5803**.

   `ColorCameraSubsystem` reassembles the frames, republishes them to the
   CameraServer, and pushes detections to the dashboard. Class names come from
   `src/main/deploy/classes.json` (`blue`, `red`, `yellow`, `green`).

2. **OpenCV color blobs (legacy)** — `OpenCvSubsystem` runs HSV thresholding on a
   USB camera directly on the controller. Enabled/configured from the dashboard.

Model files and the Python service live under `src/main/deploy/` and are deployed
to `/home/lvuser/deploy` on the target.

---

## Hardware

- **Controller:** VMX‑pi (RoboRIO‑compatible runtime), team #8.
- **Motors / encoders:** Studica TitanQuad (motors 0/1/2 = left/right/back omni
  wheels, motor 3 = lift).
- **IMU:** NavX (SPI / MXP).
- **Range sensors:** Studica Lidar (USB), 2× ultrasonic, 2× Sharp IR.
- **Manipulator:** servos for claw, lift, turn, extend and the ball‑drop arm.
- **Vision:** USB camera + Raspberry Pi running the YOLO service.

Pin assignments and tuning constants live in [`Constants.java`](src/main/java/frc/robot/Constants.java).

---

## Build & deploy

This project uses the **2020 WPILib toolchain**. Install WPILib 2020 (provides the
JDK, Gradle plugin and vendor maven), then:

```bash
./gradlew build            # compile + assemble
./gradlew deploy           # deploy to the VMX‑pi target (on the field network)
```

> The bundled `gradlew` targets Gradle 6.0.1; build with the WPILib 2020 JDK.

Vendor dependencies are declared in `vendordeps/` (WPILib New Commands, Studica,
Orbbec, NavX) and `build.gradle` (Gson, NavX jar in `lib/`).

To (re)deploy the vision service, copy `src/main/deploy/` to the Pi and enable
`yolo_vision.service` (systemd).

---

## Controls (teleop)

| Input | Action |
|---|---|
| Left stick | Holonomic drive (direction + speed, capped at 75%) |
| Left bumper + D‑pad | Fine translate (forward/back/left/right) at min speed |
| Right bumper + D‑pad up/down | Lift up / down |
| Right bumper + D‑pad left/right | Turn left / right |
| B | Cycle claw position |
| A | Cycle lift position |
| X | Reset encoders |
| Start button (DIO) | Arm/enable driving |

---

## Repository layout

```
src/main/java/frc/robot/
  Main, Robot, RobotContainer, Constants
  subsystems/    hardware abstractions
  commands/      DrivePad (teleop), Labyrinth (auto)
    autonomous/  autonomous toolkit (StraightDrive, StandProud, …)
  utils/         PID, geometry, logging, color detection
  enums/ exceptions/ gamepad/
src/main/deploy/ YOLO Python service + NCNN models + classes.json
vendordeps/      vendor dependency descriptors
lib/             NavX jar / VMX‑pi firmware
```

---

## A note on "competition‑time" code

Some classes are annotated as *competition‑time code* — they were written ad‑hoc
during the event for the specific arena task and are **not** part of the active
robot routine, but are kept for reference (e.g. `ShakeCommand`, `TestCommand`,
`BreakCommand`, `SortBallsCommand` + `DropBall`, and the zone‑to‑zone segment
methods in `Labyrinth`). The live autonomous sequence is the `Labyrinth`
constructor; the live teleop is `DrivePad`.

---

## License

Released under the [MIT License](LICENSE). © 2025 Bogdan Imankulov.
