# Position filter

One estimate of attitude, velocity and position from all sensors, with an uncertainty that can be believed.
Code: `core/include/fc/nav_filter.hpp`, `core/src/nav_filter.cpp`. Checked by `tests/test_nav_filter.cpp` and
`sim/nav_main.cpp` (`nav_sim`). Design agreed with Derek 2026-12-22.

**Status: runs in the simulator only. Nothing in `FlightController` uses it yet, and no real sensor feeds it.**

## Design

The IMU carries the estimate at high rate; everything else only corrects it, weighted by its uncertainty
(error-state Kalman filter, runs on the flight controller).

| Input | Corrects | Slow error the filter keeps track of |
|---|---|---|
| IMU, 2 kHz | carries attitude, velocity, position | gyro and accelerometer bias |
| Camera flow (Jetson) | velocity, each direction with its own uncertainty | scale |
| Remembered places (Jetson) | position and attitude | each place's own position error |
| MicoAir MTF-01P flow + distance | velocity, height above ground | scale; height of the ground |
| GPS | position, velocity | wander (about 1 m, minutes) |
| Baro | height | drift |
| Compass | heading | fixed offset |

Rules agreed:

1. **Camera flow and camera position are two measurements.** Flow needs texture, not recognisable objects, and works
   at high rate. Position comes only from places seen before.
2. **Uncertainty per direction.** Sideways is better than depth.
3. **One place is one data point.** A place is stored in the filter with the drone's error at that moment plus the error of
   its own objects. More looks average out the noise of looking, never the place's own error. This also replaces the
   single "vision map to GPS" offset: every place has its own, and GPS corrects them together with the drone.
4. **Places are kept out of view** and forgotten beyond 30 m. The filter has room for 8; when full, the farthest goes.
   A place refused 4 times on end is dropped (it moved, or was mistaken).
5. **Readings are applied at the time they were taken** (up to 0.25 s back) and tested against the estimate first.
6. **The two flows check each other.** A lasting difference beyond the normal makes both count for less.
7. **GPS refused for 2 s:** either GPS or the estimate is wrong and nothing on board can tell, so the claimed uncertainty
   jumps to the size of the difference.
8. **What the position is good for** (`level()`): *travel* with GPS, a known place or both flows; *slow* with one flow;
   *stop* with none (level off, then land or hand back). The filter only reports it; no action is built.

The Jetson works from its cameras alone (no IMU on the camera bar in the first version). It may be told where to look, but that
hint is not evidence.

## Results in the simulator

30 to 40 flights each with fresh sensor errors, 100 s, 6 m up, 3 m/s, light wind. "Claimed" is the filter's own 1-sigma figure.
`nav_sim` fails a flight if the claimed 95 % region holds the truth less than 90 % of the time.

| Flight | Real error at the end (m) | Claimed (m) |
|---|---|---|
| Rich scenery, everything working | 0.8 | 1.0 |
| Grassland, GPS good | 0.8 | 1.0 |
| Grassland, GPS lost at 40 s, oval | 0.9 | 1.1 |
| Grassland, GPS lost at 40 s, then 170 m straight on | 1.3 | 1.5 |
| Grassland, never GPS, oval | 0.8 | 0.8 |
| Grassland, never GPS, 270 m straight | 14.5 | 15.4 |
| ... both flows fail in turn, last 10 s on the IMU | 1.0 | 1.3 |
| Rich scenery, never GPS, oval | 0.8 | 0.7 |
| Vision wrong but sure of itself, GPS good | 0.9 | 1.0 |

- With GPS the error is the GPS's own wander; everything else holds to it.
- **Without GPS from the start, the compass is the limit, not flow:** 3 deg of heading error is 5 m sideways per 100 m. Flown
  with GPS first, heading is known to 0.2 deg, which is why losing GPS later costs so little.
- An oval closes on itself and hides drift; judge drift on the straight flights.

Found and fixed on the way: using the measured compass direction in its own sensitivity tipped the attitude by 2 deg in 100 s;
speed corrections made the filter believe it had learned its heading.

## Limits

- Sensor errors in the simulator are estimates. Flow sizes in particular (MicoAir 0.05 rad/s noise and 3 % scale, range to 8 m;
  camera 3 to 16 cm/s and 1.5 % scale) must be replaced by measurements, and the claims checked again.
- Both flows can be fooled the same way (waving grass, water). The cross-check cannot see that.
- Vision errors smaller than the normal difference between the flows go unnoticed: heading was off by 0.7 deg, claimed 0.3.
- Not simulated: camera tilt, dampers, magnetic fields of the motors, tall grass, rising ground, long hover, false places in repeating patterns.
- Time per step on the STM32H7 is not measured. Memory: 24 kB.
