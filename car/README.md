# Car controller

Copy this folder alone to run the navigation code with Node.js 18 or later. Run `node test.cjs` from this folder for a standalone check. No packages, browser, Windows utilities or simulator files are required.

The controller accepts measured samples and returns steering and speed targets. **Physical hardware integration is still required.** The project has no live LiDAR, encoder, IMU, camera, ESC or servo drivers. The example below runs without sending signals to hardware.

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
