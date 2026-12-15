# Rocket operation simulator

A C++ open loop trajectory simulator. It integrates a variable mass rocket with RK4 under constant gravity and an exponential atmosphere.

The default run drops a Falcon 9–sized vehicle from 2500 m with the engine off and prints time, altitude, velocity, and net acceleration until it reaches the ground.

## What it models

- Vehicle mass, thrust, throttle, and specific impulse (`Spacecraft`)
- Fuel burn from thrust and Isp
- Constant gravity and drag that falls off with altitude (`Environment`)
- Position and velocity updated with RK4

Altitude is the y component, in meters, relative to the landing surface.

## Build and run

Requires CMake 3.14+ and a C++17 compiler.

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel
./build/rocket_sim
```

## Tests

```bash
ctest --test-dir build --output-on-failure
```

`sim_tests` checks coasting motion against the closed-form constant gravity solution, and rejects non-physical vehicle parameters (negative mass or thrust, zero Isp, throttle outside 0–1).

## Docker

```bash
docker build -t rocket-sim .
docker run --rm rocket-sim
```

The image builds the project, runs the tests, and starts `rocket_sim`.
