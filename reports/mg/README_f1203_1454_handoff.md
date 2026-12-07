# Thunderstrike MG flight f1203_1454 (2026-12-03)

One manual flight of the drone thunderstrike (Position mode, flown by hand), recorded with your
meronomygraph_ros2 relay and onboard recorder, plus the PX4 flight log from the SD card.

- **Armed:** 14:58:03 to 15:03:02 EST (19:58:03 to 20:03:02 UTC), 299 s.
- **Bag window:** 14:56:27 to 15:03:08 EST, 401.7 s. That includes about 1.5 min on the ground
  before takeoff (the camera sees only grass) and 6 s after landing.
- **Route:** out about 35 m and back over a paved plaza and lawn, at about 1.5 m above the ground
  (barometer). Landing was about 9 m from takeoff.
- **Objects in view:** a bench with cones on it, cones and boxes at a pole base, a folding chair
  with a backpack and a cardboard box, a silver case, a red box, and a parked car.
  `figures/flight_f1203_1454_rgb_objects.png` shows examples.

## Files

| Path | What it is | Size |
|---|---|---|
| `bag/` | rosbag2 (sqlite3), recorded by your `record_bag_onboard.sh` | 1.41 GB |
| `thunderstrike.level.csv` | your level_monitor output for this recording | 0.3 MB |
| `thunderstrike.manifest.json` | recording record: run, UTC window, topics, your repo revision | 1 kB |
| `px4/px4_log_2026-12-03_f1203_1454.ulg` | PX4 SD-card log of this flight (PX4 1.15.4, Cube Orange+) | 12.7 MB |
| `msg/SensorGps.msg` | message definition for `/Thunderstrike/gps` (px4_msgs, PX4 1.15.4) | 4 kB |
| `figures/` | GPS vs cuVSLAM plot, and example colour frames | 2.7 MB |

## How it was recorded

- Your scripts from `~/Documents/meronomygraph_ros2` on thunderstrike, revision `f1f0d8b` plus
  local changes. `thunderstrike_relay.sh Thunderstrike` and
  `record_bag_onboard.sh Thunderstrike` ran in the `isaac_ros_realsense` container.
- The source domain was the drone stack's ROS domain, 4 (`THUNDERSTRIKE_SOURCE_DOMAIN=4`). The
  relay's output and the bag are on domain 73.
- `start_sensors` was **not** run. The camera and cuVSLAM came from the drone's own stack.
- **One change to your code (GPS pass-through):** `sensor_relay.py` subscribes to
  `/fmu/out/vehicle_gps_position` (px4_msgs/SensorGps) and republishes each message unchanged on
  `/Thunderstrike/gps`. `record_bag_onboard.sh` adds `/Thunderstrike/gps` to the recorded topics.
  Nothing is converted.

## Topics

| Topic | Type | Messages | Rate while armed | Notes |
|---|---|---|---|---|
| `/Thunderstrike/rgb` | sensor_msgs/Image | 1830 | 4.5 Hz | 640x480 rgb8, from `/camera0/color/image_raw` |
| `/Thunderstrike/depth` | sensor_msgs/Image | 1826 | 4.5 Hz | 640x480 16UC1 (mm), aligned to the colour image |
| `/Thunderstrike/camera_info` | sensor_msgs/CameraInfo | 5301 | 13 Hz | colour camera |
| `/Thunderstrike/odom` | nav_msgs/Odometry | 1908 | **3.5 Hz** | `odom` -> `camera0_link`, see below |
| `/Thunderstrike/gps` | px4_msgs/SensorGps | 2009 | 5.0 Hz | Here3+ GPS, see below |
| `/Thunderstrike/gnss` | sensor_msgs/NavSatFix | 0 | | empty: the drone has no NavSatFix source; GPS is on `/gps` |

While armed, the rgb, depth and GPS topics have no gap longer than 1.2 s.

## Opening the bag

The bag uses zstd compression on each message (`compression_mode: MESSAGE`).
`ros2 bag info bag/` and `ros2 bag play bag/` handle it directly. In Python, use
`rosbag2_py.SequentialCompressionReader`; the plain `SequentialReader` returns compressed bytes
that fail to deserialize.

`/Thunderstrike/gps` needs px4_msgs. `msg/SensorGps.msg` is the definition this drone uses. Build it
into any px4_msgs package for PX4 1.15, or into a one-message package, before you read or play
that topic.

## GPS (`/Thunderstrike/gps`)

- **Source:** Here3+ over DroneCAN, at 5 Hz.
- **Recorded only:** PX4 does not fuse it (`EKF2_GPS_CTRL 0`). The drone flew on vision and the
  rangefinder.
- **Fields to use:** `latitude_deg`, `longitude_deg`, `altitude_msl_m`, `eph`, `epv`, `fix_type`,
  `satellites_used`. `time_utc_usec` gives UTC.
- **Timestamps:** `timestamp` is microseconds since PX4 boot. Use the bag's receive time to line
  GPS up with the other topics: the bag's times all come from the drone's clock.
- **Quality:** a 3D fix (`fix_type` 3) the whole flight, 11 to 16 satellites, horizontal error
  estimate (`eph`) median 4.9 m.
- **Heading fields:** not valid. The Here3+ compass is disabled.
- **Against cuVSLAM:** after a 2D rotation and shift (no scale), GPS and cuVSLAM differ by a median
  of 2.2 m (90th percentile 6.4 m). Both put the furthest point 34 to 35 m from takeoff. GPS
  jitter makes the GPS path 152 m long against 74 m for cuVSLAM. Plot:
  `figures/flight_f1203_1454_gps_vs_cuvslam.png`.

## Odometry (`/Thunderstrike/odom`): two things to check before relying on it

1. **Rate.** Your relay targets 20 Hz. It gave 19.8 Hz on the bench but 3.5 Hz in flight, with
   gaps of up to 2 s. The nearest pose to an image is a median of 0.1 s away, within 0.3 s for 86%
   of images, and at most 1.0 s away. We could not tell whether
   the stack's `/tf` or the relay limited the rate, because this recording holds only your topics.
2. **Height tilt.** z falls by about 0.19 m per metre travelled: -6.6 m at 35 m out, returning as
   the drone comes back. That is a tilt of about 11 degrees from level. The barometer shows the
   drone held about 1.5 m and the ground under it varied by under 1 m, so the drop is not real.
   Horizontal distances are right: the furthest point from takeoff agrees with PX4's estimate
   within 0.1 m.

Ignore one jump: a 5.35 m step at 15:03:07 EST, 5 s after disarm, on the ground.

## Tilt log (`thunderstrike.level.csv`)

12,004 rows: `t_s, tilt_deg, pitch_deg, roll_deg`. At rest before takeoff it reads a tilt of
0.2 to 0.4 degrees with the camera 20.3 degrees down. In flight the reading includes the drone's
own pitch and roll (median 17 degrees), so it does not measure the odometry's tilt error while
flying.

## PX4 log (`px4/*.ulg`)

The PX4 log is the full SD-card log of the same power-on. Useful topics:

- `vehicle_gps_position`: the same GPS, with `time_utc_usec`.
- `vehicle_attitude` and `vehicle_local_position`: PX4's estimate from vision and the rangefinder.
- `distance_sensor`: the rangefinder.
- `vehicle_air_data`: the barometer.
- `vehicle_status`: arming state.

Timestamps are microseconds since boot; `vehicle_gps_position.time_utc_usec` converts them to UTC.
Open it with pyulog, PlotJuggler or PX4 Flight Review.
