# Car controller

The `car/` folder runs from live inputs only. Keep the folder together when copying it to the Pi. The monitor does not send speed or steering commands to the car.

## Raspberry Pi monitor

1. Extract the project to a new folder. Open `car/` and double-click **Start Car Monitor**. If prompted, choose **Execute** or **Allow Launching**.
2. With a running controller on port 8080, the launcher opens its map and telemetry. Otherwise it opens **Car Monitor.html** for direct USB input. You can also open that file directly in Chromium.
3. For direct input, choose **Connect X2** and select the YDLIDAR X2 USB adapter in the browser prompt. The display waits for complete scans. Use **Disconnect X2** to release the port and **Alt+F4** to close the window.

### Direct USB input

This view needs Chromium with [Web Serial](https://developer.chrome.com/docs/capabilities/serial), access to the serial port and an X2 with its zero bearing pointing forward. It runs without a Node server. Select only the scanner's port. The reader uses the [X2 configuration](https://github.com/YDLIDAR/ydlidar_ros2_driver/blob/master/params/X2.yaml) at 115200 baud and DTR for scanner motor control. It checks [YDLIDAR packets](https://github.com/YDLIDAR/YDLidar-SDK/blob/master/doc/YDLidar-SDK-Communication-Protocol.md) and shows the most recent turn. The arrow marks the scanner's forward axis. It points right on the map and up on the sweep. Readings disappear after 320 ms without a fresh sweep.

If the browser cannot open the port, check that the Pi user has serial access and that no other program owns the device. If the scanner is already in use by the controller, open [its monitor](http://127.0.0.1:8080) instead. The shortcut uses `curl` to find it.

### Controller input

To show motion, a persistent map, route or camera, attach the monitor to your Node.js 18+ driver. Start it once with the **same** `car` that receives your measured samples and goals. The driver must supply the encoder, gyro and any scan or camera data. The direct USB viewer does not feed the planner.

```js
const {createCar} = require('./index.js');
const {startMonitor} = require('./monitor.js');
const car = createCar();
startMonitor(car, {kiosk: true}).catch(console.error);
// Continue calling car.sense(sample) and car.operator(event) from the driver.
```

The monitor reads `car.snapshot({measured: true})` without consuming pending map updates from `car.report()`. The promise resolves to the HTTP server, which you can stop with `server.close()`. Omit `startMonitor` to run headless.

For a standalone sensor feed, `node monitor.js --kiosk` reads one JSON sample per line from standard input using the fields below. Encode typed arrays as JSON arrays. This mode has its own in-memory controller, discards its command output and waits for readings until a producer supplies them. To see the active goal and route, use the driver integration above.

Use **Overview** to fit the route and observations or **Follow** to centre on the car and zoom. Amber marks provisional observations and teal marks learned surfaces. The monitor fits straight lines to neighbouring measurements and splits them at corners and gaps. The dashed route leads to the orange goal and the blue trail shows the estimated drive. The front camera appears when the driver supplies fresh `rgba` frames.

## Measurement contract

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
