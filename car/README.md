# Car controller

The `car/` folder runs from live inputs only. Keep the folder together when copying it to the Pi. The monitor does not send speed or steering commands to the car.

## Raspberry Pi monitor

1. Extract the project to a new folder. Open `car/` and double-click **Start Car Monitor**. If prompted, choose **Execute** or **Allow Launching**.
2. With a running controller on port 8080, the launcher opens its map and telemetry. Otherwise it starts a local Python 3 helper for optional Pi sensors and opens the USB viewer in Chromium. The helper needs no extra packages. Opening **Car Monitor.html** directly, or running without Python, gives LiDAR-only input.
3. For direct input, leave **YDLIDAR X4 Pro** selected or switch to **YDLIDAR X2** or **RPLIDAR A1M8**. Click **Connect**, then choose the scanner's USB adapter in the browser prompt. The monitor displays the first complete turn it receives.
4. Use **Disconnect** to stop the scanner and release the port before switching models or closing the window with **Alt+F4**.

### Direct USB input

This view needs Chromium with [Web Serial](https://developer.chrome.com/docs/capabilities/serial) and access to the scanner's USB serial adapter. It runs without a Node server. Choose the model before connecting because serial speeds and motor signals vary.

| Model | USB connection |
|---|---|
| YDLIDAR X4 Pro (default) | Uses the [X4 Pro serial settings](https://github.com/YDLIDAR/ydlidar_ros2_driver/blob/master/params/X4-Pro.yaml) at 128000 baud. Streams automatically. The viewer accepts [0.12–10 m](https://github.com/YDLIDAR/YDLidar-SDK/blob/master/doc/Dataset.md) and treats [reflection and ambient light flags](https://futuranet.it/wp-content/uploads/2024/07/YDLIDAR-X4PRO-Development-manual-V1.0240124.pdf#page=6) as missing returns. |
| YDLIDAR X2 | Uses the [X2 serial settings](https://github.com/YDLIDAR/ydlidar_ros2_driver/blob/master/params/X2.yaml) at 115200 baud and checks the [packet checksum](https://github.com/YDLIDAR/YDLidar-SDK/blob/master/doc/YDLidar-SDK-Communication-Protocol.md). No scan command is sent. |
| RPLIDAR A1M8 | Uses the standard SLAMTEC USB adapter at [115200 baud](https://github.com/Slamtec/sllidar_ros2/blob/main/launch/sllidar_a1_launch.py), [controls the scanner motor with DTR](https://github.com/Slamtec/rplidar_sdk/blob/master/sdk/src/sl_lidar_driver.cpp#L905-L916) and requests [standard SCAN packets](https://bucket.download.slamtec.com/f010c72be308cdc618e91746d643278185ed02b2/LR001_SLAMTEC_rplidar_protocol_v2.2_en.pdf#page=16). |

Point the scanner's zero bearing forward. It starts facing right on the map and always points up on the sweep. The map shows live observations, confirmed surfaces and a blue trail of estimated motion. Live returns disappear after 320 ms without a fresh sweep. **Sensor inputs** shows the last complete turn and live motion inputs.

### Checking X4 Pro performance

Connect the stock USB adapter and watch **Telemetry** for a few seconds. The monitor measures complete sweeps per second (Hz) and samples per second over roughly three seconds. The sample count includes readings with no return and readings flagged for interference. **Valid returns** counts just the usable distances in the latest sweep. Open **Sensor inputs** to compare the live rates with the scanner's ratings.

The [X4 Pro datasheet](https://www.ydlidar.com/static/upload/file/20260615/1781510224793974.pdf#page=4) lists 5,000 samples/s and 6–12 sweeps/s. At full sampling speed, 6 Hz gives about 833 samples per turn and 12 Hz gives about 417. The monitor uses all valid X4 Pro returns and schedules a redraw when each turn arrives. The stock USB connection uses 128000 baud. Motor speed is set by the separate [M_CTR input](https://www.ydlidar.com/static/upload/file/20260615/1781510224793974.pdf#page=5), so the monitor cannot request a particular RPM over serial.

If the map stays empty, wait a few seconds for the connection message. For **No USB data**, check scanner power, the data cable and the selected port. If bytes arrive without scans, disconnect and check the model and port. If the A1M8 replies without completing a turn, check that its head is spinning.

If the browser cannot open the port, check that the Pi user has serial access and that no other program owns the device. If the scanner is already in use by the controller, open [its monitor](http://127.0.0.1:8080) instead. The shortcut uses `curl` to find it.

### Scanner map memory

Park where the scanner can see several fixed surfaces, such as the corner of a room. The amber lines should start turning teal after about two to three seconds. **Permanent** counts confirmed 10 cm map cells. Each cell retains its measured surface position so diagonal walls can be drawn at their actual angle. The small LiDAR sweep stays live.

For a stationary bench test, select **Map → Fixed scanner**. The viewer locks the current position, heading and travel while live scans continue to update the map. Both motion sources read **Fixed**. If the map already shows duplicate walls or a trail from standing still, choose **New map** to clear it and start from zero. **Turn off Fixed scanner before moving the car.** The setting applies to the selected scanner for this page session only.

The viewer counts a cell once per tracked sweep. It needs at least 10 observations over two seconds, or seven over 1.2 seconds from positions at least 38 cm apart, with hits on at least 55% of the sweeps. A stationary object can qualify. Four separate sweeps measuring clear space through its old location can remove it. Missing returns, obstructions in front of it and uncertain tracking do not erase it. The viewer keeps up to 12,000 cells per scanner model and drops the least recently observed cells if full.

Use **Map → Save map** before closing the page. The JSON file contains the confirmed surfaces and scanner position and heading at save time. Select the same model and use **Map → Load map** to restore it. For a brief disconnect on the same page, the viewer retains the confirmed map automatically. Keep the scanner in the same position and orientation when resuming. Use **New map** to reset the map, trail and starting position if the scanner moved while disconnected or the estimates drifted.

These files are for the USB viewer only. They do not change the driving controller's map or commands.

### Automatic motion sources

Automatic tracking is on by default. The **Rotation** and **Travel** labels show the active inputs.

| Available inputs | Rotation | Travel and speed |
|---|---|---|
| LiDAR | LiDAR | LiDAR |
| LiDAR and encoder | LiDAR | Encoder |
| LiDAR and gyro | Gyro | LiDAR |
| All three | Gyro | Encoder |

`motion.js` compares consecutive sweeps to estimate only the missing parts of motion. With a gyro it holds the measured turn fixed. With a wheel encoder it uses the measured wheel arc, accounting for the left wheel's offset during a turn. With both, it skips LiDAR motion estimation entirely. The controller can still align map positions for wheel slip without changing the heading, speed or travel.

Start in a room with visible corners. Slowly push the car forward, then turn it. Watch the heading, speed and trail. In the USB viewer with LiDAR alone, a change in pose must explain the scan better than staying still, with support from separated parts of the scene. Slow movements can take several sweeps to register. A very restricted view can hide real motion.

LiDAR estimates need at least two overlapping turns and can drift, particularly around moving objects or in long, uniform corridors. A dash means no reliable source. The controller requests zero motion while an estimate is unavailable. The USB viewer shows the scan even when it cannot estimate motion.

### One AS5600 encoder on the Pi

1. Mount a [diametrically magnetized magnet](https://look.ams-osram.com/m/3ac60b27c91075b5/original/AS5600-FS000133-2-00.pdf#page=3) on the left rear wheel shaft, centred over the stationary sensor. The defaults assume one magnet turn per wheel turn, 108 mm wheel diameter, 235 mm rear track and a scanner 188 mm ahead of the rear axle. Check the dimensions in `motion.js` against your car.
2. Power down first. On a [Pi 40-pin header](https://pinout.xyz/pinout/i2c), connect SDA to physical pin 3 (GPIO 2), SCL to pin 5 (GPIO 3), and GND to pin 6. Use pin 1 for 3.3 V only if the breakout accepts that supply. Verify the board's labels and pull-ups before connecting. [Pi GPIO uses 3.3 V](https://www.raspberrypi.com/documentation/computers/raspberry-pi.html#gpio). Keep 5 V off SDA and SCL.
3. [Enable I²C](https://www.raspberrypi.com/documentation/computers/configuration.html#i2c) and make sure your user can access `/dev/i2c-1`. Use one standard AS5600 at address `0x36`. Two chips with that address would need separate buses or a multiplexer. The helper reads one.
4. Double-click **Start Car Monitor**. Open **Sensor inputs** (the pulse icon). Check for **AS5600 Ready** and slowly turn the wheel forward. One turn should add about 1,024 ticks. If the count decreases, set `ENCODER_DIRECTION = -1` in `monitor/pi.py` and relaunch. For gearing, set `TURNS_PER_WHEEL` to the number of magnet turns per wheel turn.

The helper checks the [AS5600 magnet status and 12-bit raw angle](https://www.mouser.com/pdfdocs/AMS_AS5600_Datasheet_EN.PDF#page=18), tracks wraparound and rebases after disconnects. A missing, weak or strong magnet relinquishes travel to LiDAR. The sensor must turn less than half a revolution between successful reads to resolve direction. Test at low speed with the drive disabled.

### Optional gyro

The launcher looks for a [Linux IIO angular velocity channel](https://www.kernel.org/doc/Documentation/ABI/testing/sysfs-bus-iio) with `in_anglvel_z_raw` and a scale under `/sys/bus/iio/devices/`. The gyro needs a working kernel driver. Mount the Z axis upright. Confirm zero rate at rest and a positive rate turning left. Adjust `GYRO_BIAS` and `GYRO_DIRECTION` in `monitor/pi.py` if needed. Other gyro drivers can supply `gyroZ` directly to the controller.

### Controller input

For a persistent map, route or camera, attach the monitor to your Node.js 18+ driver. Start it once with the **same** `car` that receives your measured samples and goals. Your driver supplies scans and any optional hardware readings. The direct USB viewer does not feed the planner. The controller expects the calibrated X2 scan format below.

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

Call `sense(sample)` with a fresh sweep or motion measurement. A LiDAR-only driver can send just `{time, rangeMM}` each turn. Send motion samples as they arrive, normally at 60 Hz. Omit a field between updates. Zero is a valid reading. Send `null` for a disconnected encoder or gyro, or let it expire after 250 ms. The next usable scan can take over that channel. A returning encoder starts from a fresh baseline. Check `report().sources` for the active providers. A malformed packet or non-increasing timestamp latches a fault until restart.

| Input | Meaning |
|---|---|
| `time` | Strictly increasing seconds on a shared monotonic clock |
| `ticks` | Optional signed cumulative left rear encoder count, 1,024 counts per turn |
| `gyroZ` | Optional yaw rate in rad/s, positive left |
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
