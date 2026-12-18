# Mechatronics Car Program

Welcome to our Mechatronics Car repository! This repo contains code that will help the car be driven remotely and eventually autonomously.

## Autonomous navigation

- [Car controller](./car/) runs on Node.js 18+ and handles sensor fusion, obstacle memory, route planning and steering. The Pi driver provides measurements and handles actuator I/O.
- [Pi screen](./car/#raspberry-pi-monitor) uses live inputs only. Open `car/` and double-click **Start Car Monitor**. It opens your active driver or lets you connect a **YDLIDAR X4 Pro** (default), **YDLIDAR X2** or **RPLIDAR A1M8** over USB in Chromium.
- [Motion sources](./car/#automatic-motion-sources) start with LiDAR alone. An AS5600 wheel encoder takes over travel and a supported gyro takes over rotation independently as their readings arrive.
- [Browser demo](./sim/) lives in `sim/Car Monitor Demo.html` with the simulated courses and tests.
- [Simulator](./sim/) runs the same controller with virtual sensors. Keep both folders together and open `sim/Start RC Lab.cmd` on Windows. The [desk test replay](./sim/RC_Lab_Desk_Test.mp4) shows the controller in action.

Use `car/` and `sim/` for development.

## Main tools
- Tools are pending

## Prerequisites
- Prerequisites are pending

## How to run

1. Clone the repo via URL or run `git clone https://github.com/Jammbit/Mechatronics ` in a terminal.
2. 
3. 
4. 
