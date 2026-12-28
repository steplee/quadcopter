# Quadcopter

Rust tools for simulating an airborne X quad, estimating its state, and tracking position and yaw setpoints. The headless pipeline accepts the same inputs one frame at a time from a live source or a recording. The Linux desktop app uses egui and wgpu.

## Launch the desktop workflow

```sh
cargo run -p quad-desktop
```

The app opens on **Simulation**. Choose **Relative** or **Absolute** in Mission, then edit the takeoff, ordered legs or waypoints, and geofence. Use **Save plan** or **Open plan** to reuse a mission JSON file. Edit wind in **Simulation**. In **System**, use **Airframe** for the project, **Sensors** for simulated sensor errors, **Filter** for magnetic heading and estimator noise, and **Controller** for gains and limits. **Run mission** uses the current project and settings, then opens **Replay** automatically. Enter a path in **Record to disk** to stream a binary recording during the run. In Replay, **Save copy** saves an existing run to a new file.

## Run from the CLI

```sh
cargo run --release --bin quad -- simulate mission.qlog
cargo run --release --bin quad -- replay mission.qlog reprocessed.qlog
cargo run -p quad-desktop -- reprocessed.qlog
cargo test --workspace
```

The default test flight starts on the ground at latitude −77.102876°, longitude 39.01°, altitude 0 m. It climbs to 5 m, flies east 20 m, north 10 m, west 20 m, and south 8 m at that altitude, then descends to the ground 2 m north of launch. The controller advances after settling at each waypoint. An inelastic, no-slip ground plane models touchdown and the motors stop for the final second. The default run has a 120 s time budget. Use `quad simulate mission <output.qlog> <seconds> [project.json|-] [seed]` to change it or use a custom airframe.

The CLI creates new output files. Use `quad --help` for options. The open-loop scenarios are `hover`, `free-fall`, and `roll`. The closed-loop scenarios are `closed-hover` and `waypoint`. The latter changes its X setpoint from 0 to 2 m at 5 seconds. Closed-loop runs start on a scripted hover trim while the filter initializes. Use `-` in place of the project path to use the reference quad, optionally followed by a numeric seed. An optional `--config sensors.json` accepts the `simulation` object from a generated recording header to set the noise, IMU resolution, clipping limits, seed, and pressure reference.

The simulator advances every 2 ms. Truth, gyroscope, and accelerometer are recorded every 10 ms, pressure and raw magnetometer every 40 ms, and GPS position every 200 ms. Enabled streams include time zero. The model applies thrust immediately and uses a fixed atmosphere. The default noise profile models high-precision local GPS with 0.10 m horizontal and 0.30 m vertical standard deviation. **System → Sensors** lets you add independent Gaussian and uniform GPS noise per east, north, and up axis. Enter Gaussian standard deviation and uniform half-width in metres. The uniform component defaults to zero. The hover and waypoint checks use the default noise profile. The named diagnostic scenarios use the airborne model. The default mission enables the ground plane.

Wind defaults to calm. Set a mean ENU wind or a nonzero gust strength to add quadratic air-relative drag. Gusts are seeded, four-octave fractal noise sampled across space and time. Gust strength is a velocity scale in m/s, with a weaker vertical component. Wind velocity is recorded as simulation truth and can be plotted in Replay. The controller defaults use lower feedback gains, an approximately 18° tilt limit, and 0.16 s acceleration smoothing. Recordings carry the controller settings used for batch reprocessing. In **System → Controller**, **Limit target ground speed** caps the magnitude of the horizontal velocity target, including on diagonal legs. The cap starts disabled. With a cap enabled, horizontal velocity damping must be positive.

## Mission coordinates and geofences

**Relative plans** use metres. Set the takeoff offset in local east/north coordinates, then enter each leg as the change in east, north, and up from the previous point. For example, a takeoff offset of `[0, -100]` starts 100 m south of the local origin. A first leg of `[0, 0, 5]` climbs to 5 m and a second leg of `[100, 0, 0]` flies 100 m east at that altitude. The relative geofence is a horizontal radius centred on takeoff, with a default of 250 m.

```json
{
  "plan": {
    "mode": "relative",
    "takeoff_en_m": [0, -100],
    "legs_m": [[0, 0, 5], [100, 0, 0]],
    "geofence_radius_m": 250
  }
}
```

**Absolute plans** use WGS84 latitude and longitude in degrees and ellipsoid altitude in metres. Give a takeoff location and an ordered list of geographic waypoints. Specify the geofence by listing its latitude/longitude vertices in boundary order. The horizontal coordinates are projected into a local east/north tangent frame at takeoff. Vertical targets are the waypoint altitude minus the takeoff altitude. [ESA geodetic conversion](https://gssc.esa.int/navipedia/index.php?title=Ellipsoidal_and_Cartesian_Coordinates_Conversion), [ESA local ENU transform](https://gssc.esa.int/navipedia/index.php/Transformations_between_ECEF_and_ENU_coordinates)

```json
{
  "plan": {
    "mode": "absolute",
    "takeoff": {"latitude_deg": 40, "longitude_deg": -2, "altitude_m": 80},
    "waypoints": [
      {"latitude_deg": 40, "longitude_deg": -2, "altitude_m": 85},
      {"latitude_deg": 40, "longitude_deg": -1.9998, "altitude_m": 85}
    ],
    "geofence": [
      {"latitude_deg": 39.999, "longitude_deg": -2.002},
      {"latitude_deg": 39.999, "longitude_deg": -1.998},
      {"latitude_deg": 40.001, "longitude_deg": -1.998},
      {"latitude_deg": 40.001, "longitude_deg": -2.002}
    ]
  }
}
```

```sh
cargo run --release --bin quad -- simulate mission flight.qlog --plan mission.json
```

The boundary counts as inside. The geofence checks raw GPS fixes before issuing control commands, including fixes the estimator rejects. For WGS84 input, use the takeoff-anchored `geodesy::LocalFrame::position` to convert fixes to local metres. In a relative plan with an offset takeoff, add that E/N offset to the converted fix. A fix outside the boundary, or a gap of **GPS loss timeout (s)** without a GPS fix, immediately begins a descent at the configured descent speed. The timeout defaults to 10 seconds and also applies when the spatial geofence is disabled. If GPS never arrives, the timer starts with the mission.

A geofence landing targets the breach fix and uses current GPS for horizontal feedback while fixes are fresh. GPS-loss landing descends without horizontal position correction. Both use fresh barometer altitude and rate when available, then fresh GPS altitude, then the estimator for vertical feedback. Attitude and body rates come from the existing estimator. The landing remains active if GPS returns or reports an inside position. At touchdown the runtime enters its latched motors-off state. Replay shows the flight state and landing reason.

## System configuration and replay

**System → Sensors** sets the simulated field strength, declination, and inclination, plus magnetometer noise, sensor offset, and per-axis gain. **System → Filter** lets you enter the expected local field, heading uncertainty, and stored calibration. To correct a simulated sensor with offset and gain, use that offset and the reciprocal of each gain. The default simulator uses a synthetic field and identity calibration. Use your site's field and the mounted sensor's calibration for live data. The filter rotates the calibrated magnetic reading using the estimated attitude, accounts for declination, and rejects implausible measurements. [NXP eCompass calibration and tilt compensation](https://www.nxp.com/docs/en/application-note/AN4246.pdf)

Open **System → Airframe** to enter component masses, positions, and box dimensions, plus motor positions, spin directions, and thrust parameters. Set each motor's mass using a mass component. Motor positions determine thrust geometry. Component positions and dimensions determine balance and inertia. The amber marker shows the center of mass. Project JSON is the input to the simulator.

Enter a GLB path to use a static visual reference in the editor. Relative paths are resolved from the project directory in the editor and from the recording directory in replay. The viewport shows embedded static triangle meshes with base material colors. Adjust offset, rotation, and scale in **Model alignment**. The simulator continues to use the parametric motor and mass data.

Open the **Replay** tab or pass a recording path to the desktop app. Play, pause, scrub, or step by frame. Drag the divider to resize the viewport and plot. **Overview** frames the route. Click the 3D view and press **F** to orbit the true position, or the best available position in a recording without truth. Drag with the left mouse button to turn and scroll to change orbit distance. Press **F** again to hold the current camera pose and fly with **WASD** along the viewing axes. Speed increases with height above the ground, starting at 4 m/s. Hold **Shift** to triple it. Left-drag turns the free camera in place. The pink dot shows the most recent GPS fix at or before the playhead. Trails show positions up to the playhead, and the ground grid changes spacing with zoom. Its red and green axes mark east and north. Select a plot to inspect state, raw and ideal IMU including magnetometer, GPS, pressure, rotor commands, or position error. **Mag calibration** opens an equal-scale body XY view with a unit reference circle, the latest recorded calibration ellipse, and raw magnetometer samples as dots. Logs can contain recorded and reprocessed estimates and commands together. Sensor-only logs open in the same UI.

## Build a recording

The binary `.qlog` container starts with seven ASCII bytes `QUADLOG` followed by the version byte `0x01`. Each subsequent record is a 4-byte little-endian unsigned byte count followed by a named-field MessagePack map. Record sizes are limited to 16 MiB. The first record is the version 1 header, followed by zero or more frame records. Use the header from a generated log as a starting point. Required fields are `version`, `units` (`"SI"`), `world_frame` (`"ENU"`), `body_frame` (`"FLU"`), `airframe` (mass properties and four motors), and `reference_pressure_pa` (pressure at local Z = 0). A project, initial yaw, simulation parameters, controller, filter, and mission settings, scenario, replay settings, and geographic origin are optional. When present, `geographic_origin` holds `latitude_deg`, `longitude_deg`, and `altitude_m` for the ENU origin. Local positions are in metres, referenced to the same origin throughout the log. World X points east, Y north, and Z up. Body X points forward, Y left, and Z up. Yaw is measured from east toward north. Body-to-world quaternions use the array order `[x,y,z,w]`. Inertia matrices use nine entries in column-major order.

Local positions, state, controls, and physical sensor readings use single-precision floats in recordings and telemetry. Older double-precision recordings remain readable. Geographic latitude and longitude, ECEF projection, and geographic fence geometry retain double precision. Absolute geographic altitude and the projected local coordinates are single precision. Frame timestamps remain integer microseconds.

Each frame record has a strictly increasing integer `t_us` in microseconds from recording start. Include only fresh sensor samples and use omission for missing channels. Merge samples with the same timestamp into a single frame. Example decoded frame maps:

```json
{"t_us":0,"imu":{"gyro_rad_s":[0,0,0],"accel_m_s2":[0,0,9.80665],"magnetometer_ut":[0,27.53,-39.32]},"gps_position_m":[0,0,2],"pressure_pa":101301,"setpoint":{"position_m":[0,0,2],"yaw_rad":0}}
{"t_us":10000,"imu":{"gyro_rad_s":[0,0,0],"accel_m_s2":[0,0,9.80665]}}
```

For estimation, provide a stationary startup interval with at least 50 IMU samples and a GPS fix. When `filter.compass` enables a calibrated magnetometer, the estimator uses its samples to initialize true heading and correct gyro drift. Use the optional `imu.magnetometer_ut` field for fresh, raw body-FLU vectors in microtesla. If no usable magnetic observation is available during initialization, the estimator can use the header's `initial_yaw_rad` or `quad replay … --yaw-deg <degrees>` as a starting heading. `magnetic_heading_aiding` on an estimate reports a recent accepted magnetic update. A frame's optional `magnetic_calibration` supplies a new offset and symmetric correction matrix before that frame is estimated. Recordings from before compass support remain readable. The replay command preserves the recorded channels and appends `replay_estimate` and `replay_control`. Setpoints persist until replaced. A frame with `landing_reason` records a latched override and lets reprocessing use the same direct landing feedback. Available values are `geofence_breach`, `gps_timeout`, and `remote_command`. The `gps_fusion_disabled` flag records whether GPS samples are bypassed by the estimator and preserves that behavior in replay. A frame with `motors_inhibited: true` commands zero thrust, including in reprocessing. The `flight_status` field captures the launch and disarm lifecycle. The `estimator_reset` field marks reinitialization after ground reacquisition. Use `--estimate-only` to process a log without rotor allocation.

Use `recording::Reader` and `recording::Writer` for streaming I/O. For live capture, feed every local frame to the writer after `MissionRuntime::step` or `FlightLink::step`, before any best-effort telemetry selection. This preserves each supplied sensor sample, estimate, setpoint, and control output at its original rate. The simulator records frames at 100 Hz with the original cadence for each sensor. The estimator takes timestamped `telemetry::Observation` values with physical units. The controller takes an estimate and a local setpoint and returns four normalized thrust fractions. Mission planning and geofence checks live in `mission`, and geographic projection lives in `geodesy`. These algorithms do not need the simulator or a recording.

The runtime adapter in `pipeline` converts log measurements and configures the estimator. For replay, `Pipeline::step` uses the recorded setpoints. To plan on the current tick, call `estimate`, pass `landing_navigation()` to the mission safety check, choose a setpoint, then call `control` with the same estimate. The caller owns transport, clocks, and actuator arming. At the actuator boundary, `pwm::Pwm` maps normalized thrust requests to configurable pulse widths and returns disarmed widths for an absent command or when disarmed. The simulator integrates normalized thrust directly. PWM signal generation and hardware I/O are runtime responsibilities.


## Command and control link

`link::CommandClient` and `link::FlightLink` exchange typed, serializable messages. Give each client its own fresh session ID and register it on the shared `FlightLink` with `register_session`. Send the same best-effort telemetry to every listener. Route receipts by `receipt.id.session` to the requesting client. The caller owns clocks, delivery, and session establishment. A local UI and a remote laptop use the same messages and session rules.

- On the remote side, submit `Launch { launch_epoch }`, `LandNow`, `SetGpsFusion { enabled }`, or `CalibrateMagnetometer`, then call `CommandClient::poll(now_us)`. Forward each `Send` to the flight side and pass receipts to `CommandClient::receive`.
- On the flight side, pass requests to `FlightLink::receive` with a `MissionRuntime` and return its receipt. Call `FlightLink::step` with local sensor frames and ground contact. It returns the control tick, completed command receipts, and best-effort status, raw sensor, estimate, and event messages. Telemetry carries measurement timestamps and can be dropped or reordered without repair. Flight status is published when it changes and once per second.
- Commands retry every 250 ms for up to 10 seconds by default. A receipt confirms application or gives a rejection reason. A timeout or an aged-out outcome leaves execution unconfirmed. Repeated requests reuse the same ID and never repeat the action within a session. The receiver can execute newer requests when older packets are missing.
- `LandNow` is confirmed when the request is latched for the next observation. Touchdown is a separate event. GPS fusion can be disabled after estimator initialization. The GPS geofence and GPS-loss watchdog still use raw fixes. GPS setting sequence numbers are scoped to their issuing session. Accepted changes from different sessions apply in arrival order.
- `CalibrateMagnetometer` starts only with motors off and keeps launch blocked while collecting. Clients receive `MagnetometerCalibration` telemetry with a rotation instruction, sample count, and axis coverage. Render the instruction with `CalibrationInstruction::text()` or translate the enum. Rotate the powered sensor through full turns in multiple orientations, including upside down. The runtime fits an offset and a symmetric three-axis correction matrix, checks coverage and fit quality, and reports the new parameters on success. It records the update and reinitializes the filter. Calibrations time out after 60 seconds and retain the previous settings on failure. The issuing client keeps retrying for the calibration window plus its usual receipt timeout. A host can persist the reported parameters in `filter.compass.calibration` for use after restarting. [PX4 compass rotation guidance](https://docs.px4.io/main/en/config/compass)


### Launch and disarm

A new flight runtime starts **Off**. Use the launch epoch advertised in its latest ready **Off** status to submit `Launch { launch_epoch }`. The request remains pending until the next fresh observation confirms ground contact, stationary IMU readings, fresh GPS, and a usable estimate. The final receipt confirms activation or explains the rejection. A land request cancels a pending launch.

Touchdown ends the current flight and latches the motors off. Leaving the ground-contact state or receiving fresh sensor readings does not clear that latch. The next flight requires a new launch epoch, so delayed packets from a previous epoch cannot restart the motors. A new launch restarts the mission from the first waypoint. On relaunch, relative legs and their radius rebase to the new takeoff fix. Absolute waypoints and polygon boundaries stay fixed.

At the hardware boundary, pass the host's arming permission combined with `!output.motors_inhibited` to `Pwm::pulse_widths_us` so an Off state uses disarmed pulse widths. The simulator's **Run mission** action authorizes one local launch. It stops after touchdown without requesting another.

### World Magnetic Model

Supply the boot GPS fix as `Frame.gps_geographic` (WGS84 latitude and longitude with ellipsoid height in metres) alongside `gps_position_m`, which remains the local position input. The runtime samples WMM at the first usable geographic fix while off. It uses the host's boot UTC date by default. Call `MissionRuntime::set_boot_date` before the fix to supply a trusted GNSS date. If a fix or a supported date is unavailable, the configured field remains in use. Geographic simulations use their origin and 2025-01-01 so repeated runs are deterministic.

The binary log preserves the location, UTC days since 1970-01-01, and ENU microtesla vector in `wmm_sample`. Live runs write it on the bootstrapping frame. Geographic simulations store it in the header. Replay consumes the stored field and never consults the current date. [NOAA World Magnetic Model](https://www.ncei.noaa.gov/products/world-magnetic-model)
