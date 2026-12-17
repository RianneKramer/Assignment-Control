# PLAN: IMU hardware plugin + IMU control plugin (broadcaster)

Branch: `imu_plugin/0.0.1` · Language: C++17 · ROS 2 Jazzy · Status: **steps 1-5 implemented and run on the real ESP32; T8 (unplug), T7 and step 7 (standard broadcaster) still open, see sections 7-8**

Items marked **[A#]** are assumptions. They have been reviewed one by one: A1, A2, A6, A7, A8
confirmed; A3, A4, A5, A9, A10 were changed by you (marked **CHANGED** in section 4). The open
questions of the first review are answered (section 10); only confirming real data remains.

## 1. Goal

From `Assignment-Control.pdf` (page 1): build a ROS 2 *custom hardware plugin* that reads the IMU
sensor, and a *custom control plugin (broadcaster)* that broadcasts the IMU data. The assignment
says this is "comparable with the simple example from the ROS control lecture"
(`ROS2 basics les14 - ros2 control.pdf`: temperature sensor + `TSensorBroadcaster`).

The sensor is an **MPU6050** connected to an **ESP32**, which is connected to this computer over
USB serial (most likely `/dev/ttyUSB0`). It is not plugged in right now.

```
MPU6050 --I2C--> ESP32 (C driver, from IMU assignment) --USB serial--> ros2_control_node
                                                                        |
        imu_hardware_interface_pkg (hardware plugin)  <- reads serial   |
              state interfaces: imu_sensor/angular_velocity.*, linear_acceleration.*
        imu_control_pkg (broadcaster plugin)          <- reads state interfaces
              publishes sensor_msgs/msg/Imu on ~/imu  --> any ROS 2 subscriber
```

Out of scope for this feature: the stepper/Phidget plugins, `joint_trajectory_controller`, the dummy
hardware plugin and the trajectory experiments (other deliverables in the same PDF). The ESP32
firmware is not rewritten here (see [A3]).

## 2. Current state of the repo

- `imu_hardware_interface_pkg/` (plugin, `ImuLineParser`, `SerialPort`) and `imu_control_pkg/`
  (`ImuBroadcaster`) are implemented. `hardware_description_pkg/` holds the URDF, controller yaml
  and launch file for the IMU.
- `hardware_control_pkg/`, `hardware_interface_pkg/` are empty scaffolds (`dummy.txt` only). Used
  for the later deliverables.
- The ESP32 enumerates as `/dev/ttyACM0` here (the laptop may show `/dev/ttyUSB0`), so the port is a
  launch argument (see section 7, step 5).
- Installed: ROS 2 Jazzy, `hardware_interface` / `controller_manager` **4.48.1**,
  `imu_sensor_broadcaster` 4.42.1 (the standard one, useful as a reference to compare against),
  `xacro`, `robot_state_publisher`.
- No tests exist yet. `CMakeLists.txt` files skip copyright/cpplint on purpose (see `CLAUDE.md`);
  keep those lines.

## 3. Sources used

| Source | What I took from it |
|---|---|
| `Assignment-Control.pdf` | Deliverables, "hardware interface reads, control plugin broadcasts" |
| `ROS2 basics les14 - ros2 control.pdf` | Plugin anatomy: plugin XML, `pluginlib` export in CMake, `ros2_control` tag in URDF, `controllers.yaml`, run/check commands |
| `Assignement - IMU sensor2026.pdf` | Hardware chain (sensor -> ESP32 -> computer, wired), "use ROS standard interface" |
| `CPP_CODE_CONVENTION (1).md` | Naming/formatting rules (section 6) |
| Example files in `~/Downloads` (`temperature_sensor_hardware2.cpp`, `tsensor_broadcaster2.cpp`, plugin XMLs, `controllers.yaml`, `one_link_sensor_fake3.urdf`) | Concrete templates for the structure |

## 4. Assumptions (reviewed)

| # | Assumption | Why / what changes if wrong |
|---|---|---|
| A1 | Sensor values are exposed as **6 state interfaces**: `angular_velocity.x/y/z` (rad/s) and `linear_acceleration.x/y/z` (m/s²) under one sensor named `imu_sensor`. No orientation. | MPU6050 gives raw accel + gyro; orientation needs sensor fusion (not requested). If you want orientation, add 4 quaternion interfaces and a fusion step. |
| A2 | Serial: default `/dev/ttyUSB0`, **115200 baud**, 8N1, no flow control. Port and baud rate are URDF `<param>`s and launch arguments (`serial_port:=/dev/ttyACM0`), so changing them needs no recompile. | "Standard baud rate" is ambiguous; 115200 is the most common ESP32 default. **Checked on hardware:** the ESP32 shows up as a USB CDC device (`/dev/ttyACM0`), which ignores the baud rate: identical data at 9600, 57600, 115200 and 230400. |
| A3 | **CHANGED (follow-up to A4).** The ESP32 sends **one ASCII line per sample**: `t,ax,ay,az,gx,gy,gz\n`. Accel and gyro are already in SI units (m/s², rad/s). `t` is the ESP32 timestamp in **milliseconds since boot, 32-bit** (wraps after ~49.7 days). | You confirmed text lines, field order and SI units; the leading `t` follows from A4. The firmware is not in this repo, so if reality differs only the parser (section 5.3) changes. **Confirmed on hardware (raw dump):** e.g. `536939,-0.015,-0.348,9.901,0.002,-0.004,-0.001`, `\n` line end, one line every ~502 ms (a 500 ms delay, 2 Hz). |
| A4 | **CHANGED.** `header.stamp` comes from the **ESP32 timestamp `t`**, not the host clock. | Needs an extra (7th) state interface `imu_sensor/timestamp` (seconds, double, confirmed), because the broadcaster can only read state interfaces. Mapping to ROS time (confirmed): at the first sample store `offset = ros_now - t`, then stamp each message `offset + t`. The 32-bit counter wrap is handled by unwrapping to 64 bit in the parser. |
| A5 | **CHANGED.** The hardware plugin derives from **`hardware_interface::SensorInterface`**, not `SystemInterface` as in the lecture. | URDF uses `<ros2_control type="sensor">`; plugin XML and `PLUGINLIB_EXPORT_CLASS` use base class `hardware_interface::SensorInterface`; there is no `write()` (it is `final` in `SensorInterface`) and no command interfaces. This deviates from the lecture, so mention it in the documentation. |
| A6 | The URDF and `controllers.yaml` live in **`hardware_description_pkg`** (lecture: "probably a good idea to create a separate robot_description package"). The launch file lives there too. | If you prefer them inside the IMU packages, move them. |
| A7 | The controller is a plain **broadcaster**: no command interfaces, publishes `sensor_msgs/msg/Imu` on `~/imu`, parameters `sensor_name` and `frame_id`. | `sensor_msgs/Imu` is the "ROS standard interface" the IMU assignment asks for. |
| A8 | Package names stay `imu_hardware_interface_pkg` and `imu_control_pkg` (as scaffolded). | The convention file says `<groupname>_<year>_<functional_name>_pkg` and that the name must be approved by the project manager. Rename if your group name/year should be in there. |
| A9 | **CHANGED.** Copy the **lecture code style**: `on_init(const HardwareInfo &)`, `export_state_interfaces()` returning `StateInterface` objects with a pointer to the data, `get_value()` in the controller. | These are deprecated in the installed 4.48 but still compile (with warnings). Not 1:1: the lecture's `write()` does not exist for `SensorInterface` (A5). Need to verify at runtime that the deprecated export path still works in 4.48. Warnings stay visible in the build (confirmed, not silenced). |
| A10 | **CHANGED.** No mock/virtual device. Anything that needs the sensor waits until the ESP32 is plugged in. | Steps 3, 4, 6, 7 and tests T3-T10 cannot run before then. Parser unit tests on in-memory strings were also declined, so **no automated test runs before the ESP32 is available**; only build success and plugin registration can be checked. |

## 5. Design

### 5.1 Packages and files

Names follow the convention file: PascalCase file names, one class per file (see section 6).

```
imu_hardware_interface_pkg/
  include/imu_hardware_interface_pkg/ImuHardwareInterface.hpp
  include/imu_hardware_interface_pkg/ImuLineParser.hpp      # pure parsing, no ROS
  include/imu_hardware_interface_pkg/SerialPort.hpp         # thin termios wrapper
  src/ImuHardwareInterface.cpp
  src/ImuLineParser.cpp
  src/SerialPort.cpp
  imu_hardware_interface_plugin.xml                          # plugin blueprint (lecture p. 24)
  CMakeLists.txt, package.xml

imu_control_pkg/
  include/imu_control_pkg/ImuBroadcaster.hpp
  src/ImuBroadcaster.cpp
  imu_broadcaster_plugin.xml
  CMakeLists.txt, package.xml

hardware_description_pkg/
  urdf/imu_sensor.urdf.xacro (or .urdf)    # <ros2_control> block
  config/imu_controllers.yaml
  launch/imu.launch.xml
```

Splitting the parser and serial wrapper out of the plugin class keeps `read()` short (function limit
is 60 lines in the convention) and makes the parser testable without ROS or hardware.

### 5.2 Wiring (what must match between the pieces)

- URDF `<ros2_control name="imu" type="sensor">` [A5] -> `<plugin>imu_hardware_interface_pkg/ImuHardwareInterface</plugin>`
  and `<sensor name="imu_sensor">` with seven `<state_interface name="...">` entries (six values
  plus `timestamp`, A4).
- `controllers.yaml`: `imu_broadcaster: type: imu_control_pkg/ImuBroadcaster`, parameters
  `sensor_name: imu_sensor`, `frame_id: imu_link`.
- The state interface names in the hardware plugin, URDF and controller must be identical
  (`imu_sensor/angular_velocity.x`, ...). The lecture stresses this ("should be the same as you defined for your hardware").
- Plugin registration, exactly as in the lecture: `add_library(... SHARED ...)`,
  `pluginlib_export_plugin_description_file(hardware_interface ...)` /
  `(controller_interface ...)`, install the library and the plugin XML,
  `PLUGINLIB_EXPORT_CLASS(...)` in the `.cpp`, and the `<build_type>` export in `package.xml`.

### 5.3 Hardware plugin behaviour

Lifecycle (lecture: `on_init`, `on_configure`, `on_activate`, `on_deactivate`, `read`, `write`):

| Step | Behaviour |
|---|---|
| `on_init` | Read `serial_port`, `baud_rate` from the URDF params; validate; fail with a clear log if the baud rate is unsupported or the sensor is missing. |
| `export_state_interfaces` (lecture style, A9) | Export the six value interfaces [A1] plus `timestamp` [A4] under the sensor name from the URDF. |
| `on_configure` | Open the serial port, set raw 8N1 at the baud rate, flush. Fail (ERROR) with a readable message if it cannot open (not plugged in, no permission). |
| `on_activate` | Drop any stale bytes and reset the parser so the first sample is fresh. |
| `read` | Non-blocking read of available bytes, append to a buffer, extract complete lines, parse the newest valid one into the state interfaces. Never blocks the control loop. Returns `ERROR` only if the port is lost. Keeps the last values when no new line arrived and warns (throttled, every 2 s) only after 2 s without a sample (4 missed periods at 500 ms). |
| `on_cleanup` | Close the port. **Deviation:** not in `on_deactivate`, because the port is opened in `on_configure`; closing on deactivate would make a re-activate fail. |

Parser rules [A3]: a line is seven comma-separated numbers (`t,ax,ay,az,gx,gy,gz`); anything else is dropped and counted
(log with throttling, not on every bad line); the buffer is capped so a missing `\n` cannot grow
memory; `CR LF` is accepted.

Open design points I will decide when implementing unless you object: keep the last good sample if
no new line arrived this cycle (rather than zeros); count and log dropped lines and stale periods.

### 5.4 Control plugin behaviour

- `state_interface_configuration()`: `INDIVIDUAL` with the seven `<sensor_name>/<interface>` names
  (six values + `timestamp`).
- `command_interface_configuration()`: `NONE`.
- `on_configure`: create the publisher `~/imu` and a realtime publisher.
- `update()`: copy the six values into `sensor_msgs::msg::Imu`, set `header.stamp` from the
  `timestamp` interface (A4) and `header.frame_id`, publish. Orientation is not provided, so `orientation_covariance[0] = -1`
  as the message definition prescribes. Covariances for accel/gyro: unknown, so set `-1` too
  unless you want measured values from a calibration run.
- Read values with `get_value()` as in the lecture (A9); it is deprecated in 4.48, so expect a
  build warning.

## 6. Code conventions applied (from `CPP_CODE_CONVENTION (1).md`)

- File names PascalCase (`ImuBroadcaster.cpp`); classes PascalCase; functions, arguments and
  variables snake_case; private members end with `_`; constexpr values snake_case.
- 4 spaces, max 100 columns, braces on the same line, braces on every `if`.
- One class per file; header starts with a short comment that also spells out the acronym once
  ("IMU = Inertial Measurement Unit").
- No magic numbers/strings (interface names, defaults, buffer sizes -> `constexpr`).
- Functions <= 60 lines, <= 4 parameters, no boolean flag arguments; `override` on overrides;
  functions private to a `.cpp` are `static`.
- Namespaces lower case, not indented; no `using namespace` in headers.
- Every relevant calculation gets a `DEBUG` log (unit conversion, if any).
- Conflict to note: the convention uses `#pragma once` in its example while its snippet also shows
  `#endif`; I will use `#pragma once` only.

## 7. Implementation steps

Each step ends with something that can be built/checked before moving on. Steps marked
**(needs ESP32)** cannot be run until the device is plugged in [A10]; they can still be written and
compiled.

1. **Skeleton and registration. DONE.** Real CMake targets, plugin XMLs, empty classes that load.
   *Check:* `colcon build --packages-select imu_hardware_interface_pkg imu_control_pkg` builds;
   `ros2 control list_controller_types` shows `imu_control_pkg/ImuBroadcaster`.
   *Result:* clean build, no warnings. With a scratch URDF the plugin goes `active`,
   `list_hardware_interfaces` shows the seven `imu_sensor/...` state interfaces, and the
   broadcaster is listed in `list_controller_types` and goes `active` via the spawner. This also
   confirms the lecture-style (deprecated) export path works at runtime on 4.48 (A9). No serial
   code yet, so no device is needed.
2. **Parser + serial wrapper. DONE** (no unit tests, A10). `ImuLineParser` handles seven fields, CRLF,
   partial lines, garbage, an unbounded line without `\n`, and the 32-bit millisecond rollover.
   `SerialPort` is a raw 8N1 non-blocking termios wrapper with readable errors.
   *Result:* builds without warnings; verified on the real device (T1, T6).
3. **Hardware plugin. DONE** (`SensorInterface`, lecture-style export, A5/A9). Reads `serial_port` /
   `baud_rate` from the URDF, opens the port in `on_configure`, `read()` feeds the parser.
   *Result:* hardware goes `active` on the real ESP32. Only warning: deprecated base `on_init`
   (A9, kept visible).
4. **Broadcaster. DONE.** Parameters `sensor_name`, `frame_id`; publishes `sensor_msgs/Imu` on
   `~/imu` through a realtime publisher; skips repeated samples (update rate 10 Hz, data 2 Hz).
   *Result:* `imu_broadcaster` goes `active`, `/imu_broadcaster/imu` shows the values. Only warnings:
   deprecated `get_value()` (A9).
5. **Description package. DONE:** `urdf/imu_sensor.urdf.xacro` (`type="sensor"`), `config/imu_controllers.yaml`
   (`update_rate: 10`), `launch/imu.launch.xml` with `serial_port` (default `/dev/ttyUSB0`) and
   `baud_rate` arguments, e.g. `ros2 launch hardware_description_pkg imu.launch.xml serial_port:=/dev/ttyACM0`.
6. **Real hardware run: PARTLY DONE.** Raw line format confirmed against [A3]/[A4] (section 4, no
   parser change needed). Still open: `dialout` membership was not needed here because
   `/dev/ttyACM0` is world-writable (`crw-rw-rw-`); `/dev/ttyUSB0` on the laptop may need it.
7. **Cross-check against the standard `imu_sensor_broadcaster`: NOT POSSIBLE as planned.** It claims
   all ten interfaces including `orientation.x/y/z/w`, so it refuses to activate ("state interface
   'imu_sensor/orientation.x' is not available"); our plugin exports no orientation [A1]. Replaced
   by a message-by-message comparison with the raw ESP32 lines (T6 below).

8. **Odometry. DONE (builds, not run on hardware).** `ImuOdometry` (no ROS) integrates each new sample
   like the dummy plugin: yaw += gyro_z*dt, v += a*dt, pos += v*dt (planar, dt from the ESP32
   timestamp). The first `calibration_samples` (default 10, sensor still and flat) give the bias
   for ax, ay, gz, which also removes gravity. `ImuBroadcaster` publishes `nav_msgs/Odometry` on
   `~/odom` (`odom_frame_id` param, child frame = `frame_id`). Dead reckoning with an MPU6050
   drifts fast; expect it to be rough. Still to test on the ESP32.

## 8. Test plan (feeds the "test documentation" deliverable)

All tests were run by hand on the real ESP32 (no unit tests, A10). Raw-line comparison: a small tap
owned the real port, logged every byte and forwarded it through a virtual port to the plugin.

| ID | Scenario | Setup | Expected |
|---|---|---|---|
| T1 | Parser: valid line | real ESP32 (output logged) | seven values, SI units unchanged, timestamp converted |
| T2 | Parser: garbage / wrong field count / noise on the line / timestamp rollover | real ESP32 (e.g. wrong baud rate to produce garbage; rollover only checked by reading the code) | bad data dropped, no crash, buffer bounded |
| T3 | Plugin loads | URDF + `ros2_control_node`, ESP32 plugged in | hardware `active`, seven interfaces listed |
| T4 | Missing device | port path does not exist (ESP32 unplugged) | `on_configure` fails with a clear message, node does not crash |
| T5 | No permission | user not in `dialout` | same as T4, message mentions permission |
| T6 | Broadcaster output | real ESP32 | `/imu` message has `frame_id` from yaml, orientation covariance `-1`, stamp from the ESP32 timestamp |
| T7 | Data stops | ESP32 stops sending (reset/halt) | last value kept, warning logged, recovers when data resumes |
| T8 | Device unplugged while running | pull the USB cable | `read` returns `ERROR`, hardware goes to an error/unconfigured state, no crash |
| T9 | Rate / latency | ESP32 send rate vs `update_rate` (e.g. 50/100 Hz) | no dropped lines at the controller rate; check timestamp spacing matches the send rate |
| T10 | MPU6050 sanity | board flat and still, then moved | z accel ~9.81 m/s² at rest, gyro ~0; values change with motion |

### Results

| ID | Status | Evidence |
|---|---|---|
| T1 | Passed | Raw dump and the plugin's values agree; units unchanged (`az` about 9.8 flat). |
| T2 | Partly | The partial first line at startup is dropped and counted ("Dropped 1 invalid IMU lines"). Garbage and rollover not provoked on purpose. |
| T3 | Passed | Hardware `active`; the controller claims all seven interfaces (it activates only if they exist). `list_hardware_interfaces` was not run explicitly. |
| T4 | Not run on a missing port | `/dev/ttyACM0` existed when tested, so only the open path ran. |
| T5 | Not run | Port is world-writable here. |
| T6 | Passed | 43 of 43 messages match the raw ESP32 lines exactly; `frame_id: imu_link`; covariance `[0] = -1`; stamp steps equal ESP32 `t` steps (max difference 0.000000 s). |
| T7 | Not run | |
| T8 | Not run | Needs the cable pulled. |
| T9 | Passed (at 2 Hz) | `ros2 topic hz`: 2.000 Hz, min/max 0.500 s, std dev 0.00004 s. 50/100 Hz not testable: the firmware sends every 500 ms. |
| T10 | Passed | Tilted through x, y, z: accel reached about +/-9-10 per axis, magnitude 7.8-11.2 m/s²; gyro spiked on all axes (z up to about +/-3.8 rad/s) with a quick turn around z. Sign/direction of the gyro not checked against the motion done. |

## 9. Risks

- ~~ESP32 line format (A3/A4)~~: confirmed with a raw dump.
- **Serial permission**: `dialout` group (step 6).
- **Deprecated API (A9)**: copying the lecture style compiles with warnings on 4.48, but the
  deprecated export path could behave differently at runtime; verify in step 3 and keep the new
  API as a fallback if it does not.
- **Lecture code does not fit `SensorInterface` 1:1 (A5)**: no `write()`; URDF type becomes
  `sensor`.
- **Update rate mismatch**: `controller_manager` `update_rate` (lecture example: 10 Hz) versus the
  ESP32 send rate; set both explicitly and test (T9).
- The 32-bit rollover logic cannot be exercised on hardware (49.7 days); it is only checked by reading the code.
- The standard `imu_sensor_broadcaster` cannot be used for comparison (needs orientation interfaces).

## 10. Resolved questions and remaining work

Resolved: `t` is milliseconds since boot (32-bit); ROS time = offset at first sample + `t`; a seventh
state interface `imu_sensor/timestamp` is added; deprecation warnings stay visible; no parser unit
tests; line format and 500 ms period confirmed on the real ESP32.

Remaining: T8 (unplug), T7 (data stops), T4 with a really missing port, check gyro signs against a
known rotation, test `/dev/ttyUSB0` on the laptop (and the `dialout` group there).

## 11. Git / process

- Work stays on `imu_plugin/0.0.1`; PR to `main`. Nothing is committed until you ask.
- Build from `~/control_ws`, not from this repo (`CLAUDE.md`).
