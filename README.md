# `base_software_control`

This is the ROS2 control node baseline for the sim challenge.

1. takes as input the car's state from the simulator,
2. sends back **steering, throttle, brake and gear** commands.

The controllers here are a **baseline**: a
starting point that works, which you are expected to improve.

| | |
| --- | --- |
| Package | `base_software_control` |
| Executable | `control_exe` |
| Node name / namespace | `base_software_control` under `/polimove` (full name: `/polimove/base_software_control`) |
| Language | C++, `rclcpp` |

---

## 1. Overall structure

```
                     trajectory_db/reference_line.csv
                                   │  
                                   ▼
  ┌───────────┐  /sim_out   ┌────────────────────┐   /sim_in   ┌───────────┐
  │ simulator │ ──────────► │   control node     │ ──────────► │ simulator │
  │           │  car state  │   (this package)   │  commands   │           │
  └───────────┘             └────────────────────┘             └───────────┘
```
Inside the node there are two separate pieces:

- **A subscriber** that stores the latest car state each time `/sim_out`.
- **A timer** that runs at a fixed rate (`control_rate_hz` = 100 Hz).

The timer does **not** wait for new simulator messages. It always uses the most
recent state it has. 

Three controllers run:

| Lateral | steering angle | `ComputeLateralCmd()` |
| Longitudinal | throttle **or** brake | `ComputeLongitudinalCmd()` |
| Gearshift | gear | `ComputeLongitudinalCmd()` |

---

## 2. Build and run

From the root of your ROS 2 workspace:

```bash
colcon build --packages-select base_software_control
source install/setup.bash
ros2 launch base_software_control base_software_control.launch.py
```

The launch file starts the node under `/polimove` and loads both YAML files
from [param/](param/). If the node crashes, it restarts after 0.5 s.

**Before the first run:** check `reference_line_file` in
[param/constants.param.yaml](param/constants.param.yaml). 

You can change the gains **while the simulator is running**, without restarting:

```bash
ros2 param set /polimove/base_software_control steer_gain 0.2
```
In place of "steer_gain" you can put any ROS2 parameter.

---

## 3. Steering (lateral control)

A **lookahead proportional controller**.

The controller projects a point a few metres ahead of the car, along the
direction it is heading. It finds the closest point on the reference line and
measures how far the line is to the left or right of the lookahead point. That
distance is the **lateral error**.

```
  ─ ─ ─ ─ ─ ─ ─ ─ ─ ─ ● ─ ─ ─ ─ ─     reference line
                      ↑ lateral error
     car ■ ─ ─ ─ ─ ─ ─○  ──►          lookahead point
```
The steering angle is proportional to that error: the further away the line,
the harder the car steers towards it. The command is capped at a maximum
steering angle.

Tuning parameters: `lookahead_distance`, `steer_gain`, `steer_limit`.
Code: `ComputeLateralCmd()` in [control_node.cpp](src/control_node.cpp).

---

## 4. Speed (longitudinal control)

1. **Speed error.** Find the reference point closest to the car's CoG and read its target speed:

   ```
   speed_error = track_vx[closest] - vx
   ```

2. **Throttle or brake:**

   | Situation | Command | Formula |
   | --- | --- | --- |
   | Too slow (`speed_error >= 0`) | throttle only, brakes = 0 | `throttle = clamp(throttle_gain * speed_error, 0, 1)` |
   | Too fast (`speed_error < 0`) | brake only, throttle = 0 | `brake_demand = clamp(-brake_gain * speed_error, 0, max_brake_pressure)` |

3. **Split the brake pressure between the wheels.** A fixed share
   (`brake_bias_front` = 60 %) goes to the front axle. Left and right wheels on
   the same axle get the same pressure:

   ```
   FL = FR = brake_bias_front       * brake_demand
   RL = RR = (1 - brake_bias_front) * brake_demand
   ```

---

## 5. Gearshift

A simple rule based on engine speed:0.

| Engine RPM | Action |
| --- | --- |
| `>= upshift_rpm` (7000) | shift **up** one gear (max `vehicle.max_gear` = 6) |
| `<= downshift_rpm` (3000) | shift **down** one gear (min `vehicle.min_gear` = 1) |
| in between | keep the current gear |

Every gear uses the same two thresholds. There is no per-gear shift map.

---

## 6. Messages: what comes in, what goes out

### In: `/sim_out` (type `SimOut`, QoS best effort)

`SimOut` contains the full car state. This node uses only these fields:

| Field | Unit | Used for |
| --- | --- | --- |
| `x`, `y` | m | position of the CoG (ENU frame), used by steering and speed |
| `heading` | rad | direction the car points (ENU frame), used by steering |
| `vx` | m/s | forward speed, used by speed control |
| `engine_rpm` | rpm | gearshift |
| `gear_data` | # | gear currently engaged, used by gearshift |

Everything else in `SimOut` is available but unused so far: Frenet coordinates
`s`, `n`, `xi`, lateral speed `vy`, sideslip `beta`, accelerations `ax`/`ay`,
angular rates `omega*`, wheel speeds, brake feedback, `lap_time`, `lap_count`
and more.

### Out: `/sim_in` (type `SimIn`, QoS reliable)

| Field | Unit | Value |
| --- | --- | --- |
| `steering_cmd` | rad | steering angle from section 3 |
| `accelerator_pedal_cmd` | 0 – 1 | throttle from section 4 |
| `brake_fl_cmd`, `brake_fr_cmd`, `brake_rl_cmd`, `brake_rr_cmd` | Pa | brake pressures from section 4 |
| `gear_cmd` | # | gear from section 5 |
| `push_to_pass_cmd` | – | not used (always 0) |

---

## 7. The reference line file

The path and target speed come from `trajectory_db/reference_line.csv`.
The file has **3 rows**. Each row is one quantity, as comma-separated values.
Column `i` in every row describes the same point on the track.

| Row | Loaded into | Unit | Meaning |
| --- | --- | --- | --- |
| 1 | `track_.x` | m | x coordinate (ENU frame) |
| 2 | `track_.y` | m | y coordinate (ENU frame) |
| 3 | `track_.vx` | m/s | target speed at that point |

The file is read once in the constructor. The rows are read in order by
`ReadRow()`.

---

## 8. Parameters

Two YAML files in [param/](param/), both loaded by the launch file:

### [parameters.param.yaml](param/parameters.param.yaml): controller's gain and parameters

| Parameter | Default | Unit | Meaning |
| --- | --- | --- | --- |
| `lookahead_distance` | 3.0 | m | how far ahead of the CoG the steering looks |
| `steer_gain` | 0.15 | rad/m | steering per metre of lateral error |
| `steer_limit` | 0.35 | rad | maximum steering angle (both directions) |
| `throttle_gain` | 0.1 | s/m | throttle per m/s of speed error (max 1) |
| `brake_gain` | 10 | Pa·s/m | brake pressure per m/s of speed error (max `max_brake_pressure`) |
| `upshift_rpm` | 7000 | rpm | shift up above this |
| `downshift_rpm` | 3000 | rpm | shift down below this |

### [constants.param.yaml](param/constants.param.yaml): fixed at startup

These are read **once** when the node starts. Changing them at runtime does
nothing. Edit the file and restart the node instead.

| Parameter | Default | Unit | Meaning |
| --- | --- | --- | --- |
| `reference_line_file` | `$HOME/sim_challenge/...` | – | location of the reference line CSV |
| `control_rate_hz` | 100 | Hz | how often the timer runs |
| `vehicle.brake_bias_front` | 0.6 | – | share of braking sent to the front axle |
| `vehicle.max_brake_pressure` | 8.0e6 | Pa | maximum brake pressure |
| `vehicle.min_gear` | 1 | # | lowest gear |
| `vehicle.max_gear` | 6 | # | highest gear |

Rule of thumb: **constants** describe the car and the node and must not change
mid-run. **Parameters** are what you can change run-time.

---

## 9. Where things are in the code

```
control/
├── CMakeLists.txt                       # build config
├── package.xml                          # dependencies: rclcpp, rclcpp_components, custom_msgs
├── include/control/
│   ├── control_node.hpp                 # ControlNode class declaration
│   └── datatypes.hpp                    # small structs (commands, vehicle constants), Track, CSV reader
├── src/
│   ├── control_node.cpp                 # ★ all the logic: subscriber, timer loop, the three controllers
│   └── control_executor.cpp             # main(): starts the node and spins it
├── launch/
│   └── base_software_control.launch.py  # starts control_exe under /polimove with both YAML files
└── param/
    ├── constants.param.yaml             # fixed at startup
    └── parameters.param.yaml            # gains you can tune live
```

**Start reading at `ControlNode::TimerLoop()`** in [control_node.cpp](src/control_node.cpp).
It shows the whole cycle in one place: get the state, compute the commands,
publish them.

---

## Glossary

| Term | Meaning |
| --- | --- |
| **CoG** | Centre of gravity of the car. The simulator gives `x`, `y` at this point. |
| **ENU** | East-North-Up frame: x points east, y points north, angles are counter-clockwise from x. |
| **Heading** | Angle of the car's nose in the ENU frame (rad). |
| **Reference line** | Pre-computed path plus target speed that the car should follow. |
| **Lookahead** | Aiming at a point ahead of the car instead of at the car itself. This smooths steering. |
| **Proportional (P) control** | Command = gain × error. Simple, but it can leave a steady error and oscillate if the gain is too high. |
| **Saturation / clamp** | Limiting a command to its physical range, for example steering within ±`steer_limit`. |
| **Brake bias** | How total brake pressure is split between the front and rear axles. |
| **QoS best effort / reliable** | ROS 2 delivery modes. Best effort may drop old messages, which is fine for a fast state stream. Reliable retries until delivered, which suits commands. |
