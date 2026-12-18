# RC Lab simulator for the 2 GB Raspberry Pi 4B

Keep `sim/` and [`car/`](../car/) together. The Windows simulator runs the same navigation module you can use independently on a Pi.

For the standalone browser simulation, open **Car Monitor Demo.html** in this folder. It runs the controller against generated sensor readings and repeats the course. Rebuild it with `node sim/build-demo.cjs` from the repository root after editing shared code. All test inputs and courses live here. Run `node sim/car.test.cjs`, `node sim/diagonal.test.cjs`, `node sim/serial.test.cjs` and `node sim/monitor.test.cjs` for the controller and display checks.

![Simulated drive on the 2D monitor](monitor-preview.png)

The [moving-obstacle stress test](MOVING_OBSTACLES.md) runs headlessly with Node and can replay individual trials on the Pi monitor. The controller currently makes contact on many crossing routes.

## Run the simulator on Windows

1. Open the `sim/` folder in a writable checkout. If you downloaded the repository as a ZIP, extract it first. Double-click **Start RC Lab.cmd**. The first drive starts automatically. Keep the command window open while driving.
2. Click **Pi 4B controller** at lower left for verified Windows limits, controller memory use and estimated control times. Click **Sensor inputs** to see the measurements.
3. Click the small map or the **Overhead** view to choose a goal. After arrival, click a new destination to drive back from the current position. Use **Box** to add or remove an obstacle. **Restart** returns to the launch point, and **Forget map** clears saved observations.
4. Close the simulator window to stop the controller. Start the launcher again to reuse the saved map.

Use 64-bit Windows 10 or 11 with [64-bit Node.js](https://nodejs.org/) 18 or newer, Chrome or Edge, and the .NET Framework compiler included with Windows. This build was exercised on Windows 11 with Node 24 and Chrome. On first launch, the app verifies the bundled playwright-core-1.59.1.zip archive and uses the Windows tar.exe utility to unpack it into the ignored vendor folder. The launcher compiles Limits.cs in a temporary folder, verifies the operating system limits and opens a separate browser profile. No server, package downloads or browser extensions are required. Opening viewer.html alone leaves driving disabled.

## Try a desk

[Watch the 19-second desk test replay](./RC_Lab_Desk_Test.mp4) with eight 20 mm legs, the camera feed and the map built from sensor readings.

1. Select **Desk test** to restart with two desks along the route. This replaces any props and keeps the learned map. The first run uses 20 mm legs. For a fresh map, select **Forget map** after loading the desks.
2. Look at **Overhead** for the physical layout. The dashed outline is the tabletop and the large circles mark where its legs touch the floor. These markers are for visibility. Each leg has its actual selected diameter in both the ray intersections and contact tests. Switch to **Chase** or **Onboard** for the view under a desk.
3. Compare this with **Car's map**. The rings on this map indicate narrow clusters inferred from distance readings. Other objects can produce them too. The car receives no desk locations, leg sizes or scenario names. The camera is used for brightness only.
4. Select **Desk** and adjust **Leg diameter** from 10 to 40 mm. Click the course to place a desk or select **Desk test** for a new run at that size. Click an existing desk with the Desk tool to remove it. **Clear** removes the props from the world. It leaves the car's observations intact so you can watch them change as new evidence arrives.

The sample desks have a 1.24 m by 0.72 m top at 0.75 m height. The top and rails clear the car. The four separate cylindrical legs cross the scanning plane. A suitable route can go under a top. This example does not model low overhangs, glass or dark materials that may be hard to detect. A single-plane scanner cannot certify vertical clearance.

## YDLIDAR X2 profile

The simulation assumes the X2 with a calibrated forward zero. The [manufacturer's data sheet](https://www.ydlidar.com/static/upload/file/20260615/1781510218292159.pdf) lists 5–8 revolutions per second. The app uses the recommended fixed 6 Hz speed. At 3,000 measurements per second that is 500 samples per 360° sweep, 0.72° apart clockwise. The quoted 0.12–8 m range is for indoor targets with 80% reflectivity. An individual unit's zero angle, surface reflectivity, vibration and lighting can change the results.

| Leg diameter | Distance where the gap between adjacent beams equals the diameter |
|---|---|
| 10 mm | 0.80 m |
| 15 mm | 1.19 m |
| 20 mm | 1.59 m |
| 25 mm | 1.99 m |
| 30 mm | 2.39 m |
| 40 mm | 3.18 m |

These values use the small-angle approximation, diameter divided by the angular step in radians. Beyond that distance the leg can lie entirely between samples. A head-on ray can still hit a distant leg. Exact alignment, motion and occlusion matter. Staying stationary does not fill an angular gap.

**Timing and geometry.** After one stationary startup sweep, the simulation samples 50 rays during each of ten successive 60 Hz motion intervals. The measurement packet arrives at the end of the turn. A disconnection discards the partial sweep. The simulated beam starts about 197 mm above the floor and slopes downward by an assumed 1°. It crosses every upright in this course throughout the usable range. The controller uses only encoder and gyro history to put each beam origin and endpoint into the end-of-sweep frame. The viewer draws a representative set of lines from the current scanner to the estimated cloud. Open **Sensor inputs** to see the original measurements.

**Accuracy model.** The sheet gives typical figures of 2 cm systematic error through 1 m and 3.5% mean relative error above 1 m through 6 m. These are not per-beam noise standard deviations. For this simulated unit, physics.js applies a positive bias with that profile, varies its magnitude by up to 8% of the bias between seeds, and adds independent bounded jitter of ±(1 + 0.45 × distance in metres) mm. The relative-error model beyond 6 m is an extrapolation. Readings are rounded to millimetres and capped at 8000. Missing and saturated readings cannot clear the map. The driver uses a fixed example calibration table in `../car/fusion.js`. It receives no per-run bias, random seed or simulated pose. Real calibration requires measurements from the actual sensor. This is a measurement model, with no serial protocol, optical beam-width simulation or real hardware driver.

## Try a loss of traction

1. With **Autopilot** active, select **Slip test** while the car is moving. For the next 32 cm of driven wheel travel, the wheels spin faster than the car advances and it slides sideways. The effect rises and falls smoothly.
2. Watch **Position error** at lower right. Amber shows the position error from the encoder and gyro alone. Teal includes LiDAR corrections. The viewer measures both estimates against the simulated rear axle at the same instant. These are errors in where the car thinks it is, separate from the distance to the goal.
3. Select **Position error** to pause and compare the last ten seconds. **Steering play** changes the full reversal gap from 0° to 10°. **Drive variation** scales motor response, steering pull, wheel slip and lateral drift from 0% to 150%. Both settings affect only the simulated car. Choose **Done** to continue. Changes last through restarts in the same window.

The default 6° of play and 100% variation are example settings. The play model allows the steering shaft to move within the gap without moving the rack. For example, with 6° of play and no other variation, increasing from neutral to a 12° request moves the rack to 9°. Reducing the request to 8° leaves it at 9°. Reducing it further to 4° moves it to 7°. The horn and front wheels animate separately. Angles use equivalent road-wheel degrees.

To isolate the effects, set both sliders to zero and restart. The car still has finite steering and acceleration rates, instrument quantization and a small gyro scale error. Slip test can still introduce an isolated disturbance.

## What Windows enforces

Only the driving process runs inside the Windows Job Object. This includes perception, position estimation, obstacle memory, planning, steering, the JavaScript runtime and controller-side communication. The PC renders the world and supplies synthetic sensor samples outside that job. The car uses CPU code only. No desktop GPU acceleration is available to the planner.

| Resource | Limit |
|---|---|
| Processor affinity | At most four logical processors |
| Committed memory | 2 GiB total across the job, including native allocations |
| JavaScript old-generation heap | 1,536 MiB maximum within the job |
| CPU time | 10% of one logical processor per available slot, up to four slots. On a 24-thread i9 this is 1.66% of total host CPU after rounding down. |
| Driving updates | 60 per simulated second, with a 16.67 ms estimated budget for each |

The supervisor checks job membership, affinity, the memory ceiling and the hard CPU rate before enabling the driver. Failure to set or verify these stops the launch. The dashboard shows resident memory (RSS). The command window reports peak committed bytes at shutdown. These measurements cover different types of memory. A physical 2 GB Pi also shares its RAM with Linux, graphics and other services, so it will have less than 2 GiB available to an application.

### How to interpret the timing

Windows enforces CPU time and memory. A desktop cannot reproduce the Pi's four ARM Cortex-A72 cores, clock speed, memory bandwidth or thermal behavior through a quota. The profile uses a rough 10× single-thread time factor for the i9-12900KF, based on the relative scale of two public single-core benchmarks. This factor is a development assumption. It has not been calibrated against this workload on a physical Pi. Other PCs will give different results.

Each update times decoding, sensor processing, route searches, the map snapshot and the controller's report. Multiply that elapsed time by ten for the displayed estimate. The hard job quota also covers background writes and housekeeping. The estimate excludes browser rendering, pipe transit and asynchronous disk completion. The simulation advances in fixed steps and can slow down on a busy PC.

- **Late** counts individual updates above the 16.67 ms estimate.
- **Brake ticks** counts the updates where autopilot requests zero speed, including later updates used to work off any excess time. The simulated car takes time to decelerate. Manual control sends your own commands to the simulated actuators.
- **Budget stop** means that an autopilot command was discarded. Route searches are the most expensive part of this example. Use 1× speed for timing comparisons.

## What the car receives

The controller runs in a separate process. The launcher uses a private pipe to a dedicated browser window. The fixed-format measurement channel contains the following fields.

| Channel | Rate | Values |
|---|---|---|
| Motion | 60 Hz | Instrument time in seconds, signed cumulative left rear wheel count, gyro Z rate in rad/s |
| YDLIDAR X2 | 6 Hz | 500 unsigned 16-bit ranges in millimetres. Forward at index 0, then clockwise every 0.72°. Zero indicates no return. The value 8000 indicates saturation. |
| Camera | 7 Hz | 512 × 210 RGBA bytes. The current controller measures brightness only. |
| Command output | 60 Hz | Signed speed setpoint in m/s and road-wheel angle in radians |

The operator can set a goal relative to launch, restart, forget the map or select manual mode on a separate channel. The controller receives no true pose, wall coordinates, object labels, collision flags, scene dimensions or simulator map. It writes its own learned cells to observations.json alongside the launcher. To keep a local map from the previous layout, copy `RC_Lab_Pi4B/observations.json` to `sim/observations.json` before the first run. Keep the physical car’s map separate. The file is created after the first learned cells and replaced asynchronously. If writes fail, the map becomes session-only. Start from the same position and heading to reuse the map. This release reads earlier integer cell lists and also saves subcell positions for narrow surfaces.

## How the car learns

The rear axle starts at local (0, 0) facing +X. +Y points left. A calibrated wheel circumference and axle offset convert signed wheel counts to distance using measured gyro turn. Wheel counts are quantized to 1024 per revolution. The simulator introduces a 0.2% gyro scale error. No exact position corrections are provided.

The driver compares the requested turn with the turn inferred from signed encoder speed and gyro rate. While moving, it adjusts a bounded steering trim to reduce persistent tracking error. It suspends the update at low speeds or during sudden steering reversals. The trim is an estimate of the required correction. No shaft sensor or steering angle sensor is assumed.

The planner normally uses a minimum turning radius of 62 cm. If sustained steering near full lock produces a measured turning radius over 68 cm, the controller widens its planned turns to 72 cm for the rest of the trip and replans. Both radii are simulation choices. The controller learns when to switch from its own motion readings. It does not receive the slider values.

The standard rig supplies both wheel and gyro readings. The controller uses wheel travel and gyro rotation directly and can correct small map position errors from wheel slip while keeping the heading fixed. If either instrument stops reporting, the shared motion tracker estimates only the missing quantity from overlapping LiDAR sweeps. It rejects distant matches, large jumps, insufficient surface coverage and old data.

Run `node sim/sensors.test.cjs` for LiDAR alone, each optional sensor, both sensors, source changes and a scan-only drive. Run `node sim/scan-memory.test.cjs` for USB map learning, noisy stationary scans, moving objects, occlusion, removal and map reloads. Run `python3 -B sim/pi_sensors_test.py` to check AS5600 register handling and Linux gyro inputs without hardware.

Run `node sim/throughput.test.cjs` to feed the USB viewer X4 Pro packets at 5,000 samples per simulated second at 6, 10 and 12 Hz. It also checks close surfaces, missing sweeps and stale rate readings. Host processing time excludes browser rendering and physical USB transfer.

A first valid hit from a usable sweep blocks the path immediately. The car retains a 10 cm cell after seven separate sweeps spanning at least 1.2 s with viewpoints at least 38 cm apart. An unconfirmed hit expires after 4.5 s without further sightings. Ordinary cells clear after two measured traversals for a provisional hit or four for a saved hit. Occlusion and missing beams supply no clearing evidence.

A short cluster between depth jumps can consist of one ray. The controller retains the measured point within its grid cell and associates nearby sightings across cell boundaries. Rays passing alongside the point cannot erase it. The clearing score increases only when a beam passes within 4 mm of the point and returns at least 13 cm beyond it. For gaps wider than 9 mm the tolerance tightens to 2 mm. At a spacing over 10 mm a clear observation has proportionally less weight. It takes four full units of evidence to clear a narrow feature. A new hit resets that score. This is geometric persistence. A stationary object can become a remembered obstacle and a moved object can leave a mark until the car has a good view of its old location.

The planner estimates the distance around mapped obstacles by searching the car's grid backward from your goal. This guides Hybrid A* toward openings, even when the car initially faces away from them. It checks each forward or reverse arc for clearance. Unknown space can be explored. A search uses at most 17,000 Hybrid A* iterations, split into groups of 240 so the controller can accept more measurements and a replacement goal. It checks the result against the latest scan and estimated position before driving. Pure pursuit then follows the route using measured odometry. If the broad circular margin prevents a plan in the presence of narrow features, the planner can retry once with three overlapping clearance discs along the oriented chassis. In this mode it checks the front, middle and rear throughout each arc and limits forward speed to 0.42 m/s.

## If the car stops

Check the status above the car and the message under the map.

| Status | Meaning and action |
|---|---|
| Planning | The controller requests zero speed while searching. A new goal replaces the active search. |
| Goal blocked | A measured or remembered obstacle is inside the goal's clearance margin. Pick a point farther from the obstacle. If scans clear it, the car retries automatically. |
| Low clearance | The estimated car position overlaps a clearance margin. Check your map and the surrounding obstacles. |
| No clear route / Search limit | The planner ran out of reachable options or used its search budget. Try a closer waypoint. The car retries after the measured map or pose changes. |
| LiDAR timeout | No usable sweep for more than 320 ms. Reconnect LiDAR to resume. |
| Motion stalled | The encoder reported no progress despite a drive command. Check the car's surroundings before selecting another goal. |

Braking takes time. The physical world can constrain motion at a collision. The controller sees only the resulting instrument readings.

The flat floor, geometry, traction and sensor rates are approximations. The simulated LiDAR uses the indoor assumptions above. A real scanner, featureless corridor or moving surroundings can give larger errors. The scan matcher uses consecutive sweeps. It has no loop closure or global relocalization, so drift can accumulate. The camera supplies a brightness measurement only. This simulation has no motor interface.

## Inspect and test the code

Run these commands from `sim/`.

| Command | Purpose |
|---|---|
| `node launch.cjs` | Same capped app as the Windows launcher |
| `node check.cjs --realtime` | Four paced tests under the Windows cap. Tests a fresh map with three slips, an out-and-back trip at maximum play and variation with three slips, an obstacle change and LiDAR loss with recovery, and the two-desk course. Reports the root mean square position error for both estimates. Uses blank camera frames of the normal size and keeps its own test map in memory. |
| `node desk-tests.cjs --sweep` | Checks the scanner, missed beams, rolling motion, sparse map evidence, removal and map reloads. Runs 14 layouts at 20 mm across four motion settings, plus five other diameters on the two-desk course at all four settings. Omit `--sweep` for a short test. |
| `node motion-tests.cjs` | Tests mechanical backlash, slip, weak scan geometry and route following. Add `--sweep` for 200 simulated legs across five settings and eight random seeds. This deterministic test runs independently of the Windows timing model. |
| `node verify.cjs` | Replays recorded sensor samples and compares every command and the final map. Also checks the return trip with fresh and saved maps, replacing a pending goal, waiting for clearance and automatic recovery. |
| `node build.cjs` | Rebuild viewer.html after editing the viewer, simulated world or X2 profile |

- Limits.cs and launch.cjs set and verify the Windows limits.
- `driver.cjs` decodes instrument packets, calls `createCar()` from [the car module](../car/) and enforces the simulated deadline. The car module handles navigation and map writes.
- `../car/x2.js` contains the shared instrument constants. plant.js, physics.js, render.js, model.js and scene.js implement the world and virtual instruments.
- bridge.js, ui.js and layout.html implement the viewer and its measurement link.

The included Playwright Core 1.59.1 distribution opens the local viewer. See vendor/playwright-core/LICENSE, NOTICE and ThirdPartyNotices.txt for its terms.

## Reference points

- [Raspberry Pi 4 Model B product brief](https://pip-assets.raspberrypi.com/categories/545-raspberry-pi-4-model-b/documents/RP-008344-DS-7-raspberry-pi-4-product-brief.pdf)
- [Geekbench 6 example for a Pi 4B](https://browser.geekbench.com/v6/cpu/4741778) and [example for an i9-12900KF](https://browser.geekbench.com/v6/cpu/19131226)
- [Microsoft CPU rate control](https://learn.microsoft.com/en-us/windows/win32/api/winnt/ns-winnt-jobobject_cpu_rate_control_information) and [extended job limits](https://learn.microsoft.com/en-us/windows/win32/api/winnt/ns-winnt-jobobject_extended_limit_information)
