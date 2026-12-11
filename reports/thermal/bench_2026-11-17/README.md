# Onboard computer on the bench, 2026-11-17

Source of the paper's table "Steady-state onboard computer behavior"
(`tab:thermal`), MAXN rows. Lab, indoor; room temperature 23.3 °C (read by the user).

## What was run

- Vehicles: delta, ghost, thunderstrike (Jetson Orin NX 16GB, L4T R36.4.0, MAXN,
  fan profile `quiet`). Standing still on the bench, propellers not turning,
  camera looking at a static scene.
- Each configuration held for 10 min (the first full-stack reading 6 min, after
  21 h of running); the value is the mean over the last 4 min. Temperature
  drift in that window was below 0.2 °C/min in every run.
- Driver: `./thermal_bench.sh` (repo root). Loggers: `tools/thermal_sampler.py`
  (host, 1 Hz, sysfs only) and `tools/thermal_rates.py` (container, three small
  topics). Table: `python3 tools/thermal_table.py reports/thermal/bench_2026-11-17`.

| Configuration | What runs |
|---|---|
| idle | stack stopped, container up |
| vo_only | tab 1 with the mapper's container ended |
| map_only | camera + mapper, fixed pose (`tools/thermal_maponly.launch.py`) |
| both | tab 1: camera + visual odometry + mapper, two containers |
| full | all eight tabs of the flight stack |

## Result (mean over the three vehicles, range in brackets)

| Configuration | tj °C | margin to 99 °C | module input W | odometry Hz | depth frames integrated /s | distance-field updates /s |
|---|---|---|---|---|---|---|
| idle | 54.4 [53.5, 55.5] | 44.6 | 6.5 [6.3, 6.7] | – | – | – |
| vo_only | 56.6 [55.9, 57.4] | 42.4 | 7.8 [7.4, 8.0] | 30.0 | – | – |
| map_only | 56.5 [55.6, 57.4] | 42.5 | 7.6 [7.4, 7.8] | – | 29.5 [29.3, 29.7] | 9.6 |
| both | 57.1 [56.3, 58.1] | 41.9 | 8.1 [7.8, 8.3] | 30.0 | 29.8 [28.9, 30.4] | 9.5 |
| full | 60.9 [60.3, 61.8] | 38.1 | 11.2 [11.0, 11.3] | 30.0 | 16.6 [14.3, 18.6] | 9.2 |

- No run throttled: the three passive cooling devices stayed at state 0 and the
  clock ceilings stayed at 1984 MHz (CPU) and 918 MHz (GPU). They engage at 99 °C.
- `overnight/`: the system logs of the full stack left running 21.3 h on all four
  vehicles (2026-11-16 16:45 to 2026-11-17 14:07 local). Hottest zone: delta 63.2,
  ghost 61.5, thunderstrike 61.1, buckshee 68.5 °C.
- Under the full stack the mapper **receives** only 14 to 19 depth frames per
  second (its `depth_image_callback` rate) and integrates all of them; with tab 1
  alone it receives 30. Not thermal. Cause not isolated.

## Limits

- Module input power (`VDD_IN`) only: carrier board, camera, radios and SSD are
  not in it.
- The mapper's own figures are its mean over its last 100 frames (about 6 s),
  printed when it is ended cleanly at the end of a phase.
- buckshee is in the logs only for the first full-stack reading and is not in
  the means: another project's benchmark was running on it.
- thunderstrike's first `map_only` run had no camera (the bench script did not
  yet mirror the re-enumerated camera into the container) and is not counted.
- Not done: 15 W and 25 W modes (the power-mode change needs sudo on the drone
  and has to be made by hand), outdoor ambient, a run through a full battery.
