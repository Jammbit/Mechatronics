# Moving-obstacle stress test

**The controller failed 238 of 496 moving-obstacle trials.** Keep the tests in simulation. The results show that the current controller cannot reliably avoid objects crossing its path.

## Reproduce a trial

Run from the folder containing `car/` and `sim/` with Node.js 18 or later. No packages or hardware connections are needed.

```sh
node sim/moving-tests.cjs
node sim/moving-tests.cjs --sweep
node sim/moving-tests.cjs --sweep --json
node sim/moving-tests.cjs --case=cross-right-1.6-4-11-6 --trace
```

The short run uses 17 trials. The sweep uses 528. Each run finishes its selected cases and returns exit code 1 if any trial fails. JSON contains the case IDs. The trace prints ground truth, sensor visibility and commands to standard error at each scan and command direction change.

To see the last example on the Pi desktop, use the separate replay server on port 8081 and run

```sh
node sim/moving-tests.cjs --case=cross-right-1.6-4-11-6 --kiosk
```

For a browser window, replace `--kiosk` with `--monitor` and open [the replay monitor](http://127.0.0.1:8081). The terminal prints the outcome. A fresh in-memory controller receives the recorded samples at approximately 60 Hz. At the end the display reports **Input stopped** during the pause before the loop restarts. The simulation ends at the first contact, so the monitor never receives a collision flag. Press Ctrl+C to stop the server.

## Baseline results

| Scenario | Trials | Arrived clear | Contact while driving | Hit while stopped |
|---|---:|---:|---:|---:|
| Perpendicular crossing | 288 | 138 | 114 | 36 |
| Oblique crossing | 32 | 1 | 26 | 5 |
| Crossing from behind a wall | 32 | 1 | 31 | 0 |
| Crossing between diagonal walls | 32 | 7 | 12 | 13 |
| Two successive crossings | 32 | 31 | 1 | 0 |
| Crossing during a one-second LiDAR outage | 32 | 32 | 0 | 0 |
| Obstacle leaving the goal | 16 | 16 | 0 | 0 |
| Obstacle opening a narrow lane | 16 | 16 | 0 | 0 |
| Overtaking a slower obstacle | 16 | 16 | 0 | 0 |
| **Moving total** | **496** | **258** | **184** | **54** |
| Static controls, open room and diagonal walls | 32 | 32 | 0 | 0 |

Fourteen successful moving trials passed within 5 cm of an obstacle. There were no wall contacts or time-limit failures. During the outage tests, the timeout forced a stop early enough for the obstacle to pass at the selected timing. The car resumed after new measurements arrived.

### Timing of perpendicular crossings

Each cell gives the number of contacts in 32 trials. The obstacle crosses the original lane centre 2.8 m ahead of the launch point. Column headings are seconds after launch.

| Nominal speed | 3.0 s | 3.5 s | 4.0 s |
|---|---:|---:|---:|
| 0.6 m/s | 0 | 1 | 25 |
| 1.0 m/s | 0 | 28 | 32 |
| 1.6 m/s | 0 | 32 | 32 |

### Two failure traces

- In `cross-right-1.6-4-11-6`, the initial scan already contained the obstacle. At 3.67 s the display showed several previous positions along its path. The original route still ran straight ahead. Contact occurred by 3.80 s with a forward command of 0.78 m/s and a simulated speed of 0.784 m/s.
- In `cross-left-1-3.5-42-6`, the controller requested reverse at 3.00 s, then zero speed at 3.17 s. The car was stopped by 3.33 s. The obstacle reached it by 3.42 s.

The planner checks occupied locations along the route. It does not estimate object velocity or check where the car and the obstacle will be at the same future time. The next change to test is predicting crossing conflicts early enough to stop outside the crossing, then checking clearance before resuming.

## Test conditions

The rig uses the simulator's tyre, steering, braking, gyro, encoder and range-noise models. Eight seeds each run with 6° of steering play and 100% drive variation, then 10° and 150%. Each trial starts on a fresh map. The first sweep is stationary. Subsequent sweeps place each of 500 beams at its acquisition time during the 6 Hz rotation. The Pi renderer computes wall geometry after each scan. The controller gets a goal and sensor readings only.

The moving targets are circles of radius 20 cm, or 18 cm in the diagonal slalom. They follow prescribed straight paths and do not react to the car. Motion start and end times round to the nearest simulation tick. Scoring checks relative travel between ticks against four 15 cm body discs. Wall clearance is checked at each 60 Hz step. Arrival requires a complete stop within 22 cm of the true goal in 30 s. Trials end on arrival, first contact or timeout.

Times and distances use seconds and metres. The JSON fields `movingGap` and `wallGap` give minimum signed body clearances. `firstSeen` is the first delivered sweep containing a usable target return. `firstStopOrReverse` marks the first transition from a forward request to zero or reverse before arrival. `poseError` is peak position error. These deliberately timed encounters measure behaviour in the stated simulations. They cannot estimate real-world collision probability.
