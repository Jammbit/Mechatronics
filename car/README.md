# Car controller

Copy this folder alone to run the navigation code with Node.js 18 or later. Run `node test.cjs` from this folder for a standalone check. No packages, browser, Windows utilities or simulator files are required.

The controller accepts measured samples and returns steering and speed targets. **Physical hardware integration is still required.** The project has no live LiDAR, encoder, IMU, camera, ESC or servo drivers. The example below runs without sending signals to hardware.

## Raspberry Pi monitor

Extract the ZIP on the Pi and open the new `car` folder. Double-click **Start Car Monitor** (`Start Car Monitor.desktop`) for fullscreen Chromium. Keep the launcher with the rest of the folder. If the file manager asks, choose **Execute** or **Allow Launching**.

If you see **Invalid desktop entry** or just want the demo, double-click **Car Monitor Demo.html**. This self-contained file runs the controller and simulated instruments in your browser. It needs no server, internet access, executable permission or Node.js installation. Use the fullscreen button at the top right.

The desktop launcher opens an existing local monitor on port 8080, including a live driver or replay. Otherwise it starts the **Demo**, using the offline file when Node.js 18 or later is unavailable. Press **Alt+F4** to close the window. A demo started by the launcher stops with its window. An existing driver or replay stays running.

To start the demo manually with Node.js 18 or later from a terminal in `car/`, run

```sh
node monitor.js --demo --kiosk
```

The **Demo** badge identifies a looping drive around two 45° walls with opposite slopes. The demo generates synthetic range, wheel and gyro readings. Only those readings and the goal reach the controller. It runs in memory, leaves saved maps alone and sends no hardware commands. For a terminal launch, use Ctrl+C in that terminal to stop the server.

![Car monitor showing the estimated route between obstacles during the demo](monitor/preview.png)

Use **Overview** to fit the route and observations or **Follow** to centre on the car and zoom. The white arrow points right at launch. As in the simulator’s **Car’s map**, amber marks provisional observations, teal marks learned surfaces, and rings mark narrow clusters. The dashed teal route leads to the orange goal. The blue trail shows the estimated drive so far. Toggle **LiDAR**, **Route** and **Trail** independently.

The sidebar shows a forward-up LiDAR sweep with one-metre rings. When the driver supplies fresh `rgba` frames it switches to the front camera. Tap either preview to enlarge it. Small displays prioritise the map and telemetry. **Sensor inputs** shows a snapshot of the wheel and gyro measurements, camera timestamp and raw X2 readings. **To goal** is the straight-line distance. **Steer target** is the requested road-wheel angle.

For a windowed preview, omit `--kiosk` and open [the monitor](http://127.0.0.1:8080) in a local browser. The server listens only on loopback. The browser refreshes about eight times a second and has no driving controls. Stale scans hide the LiDAR hits and front range. If samples stop, the display marks the last known position and blanks the readings.

### Connect the live controller

Stop the demo first. In your Pi driver, start the monitor once with the **same** `car` that receives your sensor and goal updates.

```js
const {createCar} = require('./index.js');
const {startMonitor} = require('./monitor.js');
const car = createCar();
startMonitor(car, {kiosk: true}).catch(console.error);
// Continue calling car.sense(sample) and car.operator(event) from the driver.
```

The monitor reads `car.snapshot({measured: true})` without consuming pending map updates from `car.report()`. The promise resolves to the HTTP server, which you can stop with `server.close()`. Omit `startMonitor` to run headless.

For a standalone sensor feed, `node monitor.js --kiosk` reads one JSON sample per line from standard input using the fields below. Encode typed arrays as JSON arrays. This mode has its own in-memory controller, discards its command output and waits for readings until a producer supplies them. To see the active goal and route, use the driver integration above.

After changing the controller, demo or display, run `node build-demo.cjs` from `car/` to refresh the offline HTML. Run `node monitor.test.cjs` to check that the file is current and test the local server, map reporting and demo loop.

### Diagonal walls

The demo casts each LiDAR ray against finite wall segments. The screen fits straight lines through neighbouring measured positions, splits them at corners and gaps, and draws isolated observations as dots. Turn **LiDAR** off to see the walls without the latest scan overlaid. After a map reload, the display approximates walls from saved cell centres until fresh readings arrive.

The planner keeps its 10 cm occupancy grid. The controller can revise its plan when a previously hidden part of a wall comes into view. For ordinary cells with a measured surface direction, the controller ignores apparent misses within 10° of grazing the surface. It estimates these directions during scanning and learns them again after a map reload.

Run `node diagonal.test.cjs` to check the displayed lines at positive and negative angles from 5° through 85°, two slalom drives, blocked goals, doorways and wall removal. The tests check the simulated car body against the actual wall segments at every motion step. Real sensor calibration and vehicle dimensions still need validation on the car.

## Use the controller

From a script in this folder, load one controller for each car.

```js
const {createCar} = require('./index.js');
const car = createCar(); // In memory. Supply {mapFile: 'observations.json'} to persist.
car.operator({action: 'goal', goal: [2, 0.5]});
const target = car.sense({time: 0, ticks: 0, gyroZ: 0});
console.log(target, car.report().status); // Stopped until a valid scan arrives.
```

Call `sense(sample)` for each motion sample, normally at 60 Hz. Include an optional field only when a fresh measurement arrives. Do not include scene data. A sensor fault latches until restart.

| Input | Meaning |
|---|---|
| `time` | Monotonic seconds, with successive updates at most 0.15 s apart |
| `ticks` | Signed cumulative left rear encoder count, 1,024 counts per turn |
| `gyroZ` | Yaw rate in rad/s, positive left |
| `rangeMM` | Optional `Uint16Array(500)`, one X2 sweep at 6 Hz, forward first and clockwise. Zero means no return and 8000 means saturated. |
| `rgba` | Optional `Uint8ClampedArray(512 * 210 * 4)` for brightness measurement |

`sense` returns signed `speed` in m/s and `steer` in radians at the road wheels. Positive values mean forward and left respectively. These values need hardware-specific calibration before driving a servo or ESC. A missing sweep triggers a stop after 0.32 s while updates continue. If callbacks stop entirely the controller cannot issue another command. The actuator interface needs its own timeout.

## Goals and memory

- Send `operator({action: 'goal', goal: [x, y]})` separately from samples. Coordinates are metres forward and left from the rear axle at launch.
- `manual` stops autonomous commands. `start` resets the pose and keeps learned cells. `forget` resets the pose and clears the map.
- For persistence, pass a writable `mapFile` path to `createCar`. Reuse it only from the same physical start position and heading. Check `report().savedOK` and await `flush()` before exit. `saved()` returns the learned cells.
- `report(true)` includes the estimated pose, point cloud, planned path and map. `brake()` zeros the last requested command if the caller rejects it for a missed deadline.

## Source

`index.js` exposes the interface and stores observations. `controller.js` integrates odometry, tracks obstacles and follows the route. `planner.js` searches for forward and reverse paths. `fusion.js` calibrates ranges and matches LiDAR scans. `geometry.js` and `x2.js` define the vehicle, grid and scanner assumptions. Check these assumptions against your hardware. The sensor calibration in `fusion.js` is an example.
