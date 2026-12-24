# VEX V5 Odometry & PID Project

A VEX V5 Python project implementing single-wheel + inertial odometry, PID-based autonomous navigation (`oPID_Drive`, `oPID_Turn`, `oPID_Arc`), and hardware initialization for a competition robot.

- **Entry Point:** `main.py`
- **Author:** `szhu` account on computer, code by ep16180
- **Created:** April 5, 2025
- **Platform:** VEX V5 Brain (Python / `vex` library)

---

## Hardware & Port Configuration

### Motors & Motor Groups
| Subsystem | Object | Port | Reversed | Notes |
| --- | --- | --- | --- | --- |
| Drive Left | `DriveLU` | `PORT20` | `True` | Grouped in `DriveLeft` |
| Drive Left | `DriveLD` | `PORT11` | `True` | Grouped in `DriveLeft` |
| Drive Right | `DriveRU` | `PORT10` | `True` | Grouped in `DriveRight` |
| Drive Right | `DriveRD` | `PORT1` | `True` | Grouped in `DriveRight` |
| Intake | `intakeL` | `PORT2` | `True` | Grouped in `intake` |
| Intake | `intakeR` | `PORT5` | `False` | Grouped in `intake` |
| Arm | `armR` | `PORT12` | `True` | Grouped in `arm` (`COAST`, 1s timeout) |
| Arm | `armL` | `PORT9` | `False` | Grouped in `arm` |
| Dunker | `dunker` | `PORT18` | `False` | `HOLD` stopping mode *(see Known Issues)* |

### Sensors & 3-Wire Devices
| Object | Type | Port | Purpose |
| --- | --- | --- | --- |
| `color` | Optical | `PORT6` | Color detection (LED off at init) |
| `color2` | Optical | `PORT7` | Color detection (LED off at init) |
| `odom` | Rotation | `PORT13` | Tracking wheel encoder (`8.66 in` circumference) |
| `inertial` | Inertial | `PORT18` | Heading sensor *(see Known Issues)* |
| `distance` | Distance | `PORT19` | Distance measurement |
| `rotation` | Rotation | `PORT21` | Auxiliary rotation sensor |
| `lowerSwitch` | DigitalIn | `3-Wire F` | Limit switch (`upperSwitch` on `A` is commented out) |
| `clamp` | DigitalOut | `3-Wire G` | Pneumatic clamp |
| `doinker` | DigitalOut | `3-Wire H` | Pneumatic doinker |

---

## Key Features & Functions

### Initialization
- **`motorInit()`** — Sets max torque (100%) and default velocities for the drivetrain, intake, arm, and dunker; zeroes motor/sensor positions; turns off optical sensor LEDs; updates the Brain screen with init status.
- **`calibrateInertial()`** — Calibrates the inertial sensor, sets heading to `inertial_starting_deg` (`0.0°`), and updates the Brain screen.

### Odometry & Telemetry
- **`odom_location`** — Global state stored as `[x_in, y_in, heading_deg, odom_reading_deg]`, initialized to `[0.0, -60.0, 0.0, 0.0]`.
- **`odometry_update()`** — Runs in a background thread every `5 ms`, integrating tracking-wheel displacement and inertial heading changes using `sinc()` arc math.
- **`odometry_calc(odom_location)`** — Pure function equivalent of the odometry step.
- **`debug()`** — Background thread refreshing the controller screen every `100 ms` with live `x`, `y`, and `dir` values.
- **`report_odm_to_term()`** — Prints current `x, y, heading, left_velocity` to the terminal.

### Motion Control (PID + S-Curve)
- **`oPID_Drive(tx, ty, direction=1, V_MX_MAG=60, kp=0.25, kd=0.1, ki=0.001, ...)`**  
  Drives to field coordinates `(tx, ty)` using voltage control (`VOLT`), a PID distance loop with overshoot detection, heading correction, and an S-curve acceleration/deceleration factor (`kv`).
- **`oPID_Turn(tx, ty, kp=0.85, kd=0.9, ki=0.01, runtime=5, err_th=2, V_TH=3)`**  
  Turns in place to face target `(tx, ty)` using inertial heading feedback.
- **`oPID_Drive_ocilation_fix(...)`**  
  Alternate PID drive loop using `PERCENT` velocity control without active heading correction.
- **`oPID_Arc(tx, ty, ...)`**  
  Experimental differential arc-velocity controller toward `(tx, ty)` using wheel track width `DeltaL_in = 12.26 / 2`.
- **Helpers:** `coordinate_to_rot_angle_deg(x, y)`, `convert_atan_to_rotation(theta, relX)`, `Wait_for_stopping(th=5)`.

---

## Execution Flow

On startup, `main.py` executes:
1. `motorInit()`
2. `calibrateInertial()`
3. `main()` — Spawns the `odometry_update` and `debug` threads, waits `100 ms`, then runs the enabled test block (currently the diagonal run: `oPID_Turn(30.0, -84.0)` followed by `oPID_Drive(-24.0, -36.0, ...)`).

> `Competition(user_control, autonomous)` is currently commented out so `main()` runs immediately for testing.

---

## Discalimer
Old project I made, just rediscovered it.
I wanted to publish it so that I can remind myself of my past achivements. :)
