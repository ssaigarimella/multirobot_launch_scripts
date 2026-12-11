# Bench test, 2026-11-19: new PX4 serial adapters, full stack on all four

Lab, all four vehicles on the bench, standing still, propellers off. Flight
controllers powered from the laptop over USB (no battery, no transmitter), so
PX4's own preflight check fails throughout; that is expected and is the only
item that kept the console from showing READY.

Reason for the test: the PX4 serial adapters were replaced on all four vehicles.

## 1. What the new adapters are, and what had to change

Every vehicle now has two USB-serial adapters that are identical on USB:
vendor 10c4, product ea60, "CP2102 USB to UART Bridge Controller", serial
"0001". One is the new PX4 link, the other is the LoRa radio's adapter. The old
PX4 adapter was an FTDI chip, and the software told PX4 from radio by the chip.

As deployed before today, `vio_bridge.launch.py` found no FTDI and fell back to
`/dev/ttyUSB0`, and `lora_bridge_node.py` took the first CP2102, also
`/dev/ttyUSB0`. Both would have opened the same port.

The only thing that differs is the socket on the vehicle's USB hub. Listening on
both ports of each vehicle (`scripts/portprobe.py`) gave the same answer on all
four:

| Hub socket | USB name | Carries | Seen on the wire |
|---|---|---|---|
| 2 | 1-2.2 | PX4 link | uXRCE frames (0x7E) at 921600 baud, one ping per second |
| 3 | 1-2.3 | LoRa radio | radio frames (0xAA) at 115200 baud, 39 valid frames in 2.5 s |

The `ttyUSB` numbers still change from boot to boot; today the PX4 link was
`ttyUSB0` on all four.

Changes (deployed to all four by file copy; both installed files are links to
the source, so no rebuild; not committed):

- `px4_offboard/launch/vio_bridge.launch.py`: `pick_px4_serial`. An FTDI if one
  is present, else the adapter in hub socket 2, else the old default only when
  no CP2102 exists. With CP2102 adapters present but none in socket 2 it gives
  the agent a device name that does not exist, so the agent reports an open
  error instead of talking to the radio.
- `radiohive/scripts/lora_bridge_node.py`: `pick_lora_port`. The CP2102 in hub
  socket 3, else a CP2102 that is the only one and is not in socket 2, else
  none (logged every 10 s). The bridge must never open the PX4 port: its 115200
  baud would change the rate under the running agent.
- Lab repo: `console/probe_host.py` (`classify_serial`, the console's "Devices"
  cell), `flash_lora_firmware.sh` (radio found by socket; it would have picked
  the PX4 port; it also takes `FLEET_IP_<drone>` now), `tests/lora_radio_tool.py`.

Consequence for wiring: the PX4 cable belongs in hub socket 2 and the radio in
socket 3. A cable in another socket makes both links refuse to start.

## 2. Results

Bring-up of all four from the console's headless twin, with recording
(`bench1119_a`): 14:58:56 to 15:00:41, 105 s. Camera tab passed first try on all
four, preflight 10/10, every LoRa and WiFi peer heard.

PX4 link, 15 min with the full stack and recording running (`scripts/px4link.py`,
`logs/soak_px4link_1119.log`):

| Vehicle | Position rate | Longest gap | Round trip (median) | Position valid | Vision into PX4 |
|---|---|---|---|---|---|
| delta | 99.7 Hz | 87 ms | 9.1 ms | 100 % | 29.8 Hz |
| buckshee | 99.8 Hz | 70 ms | 4.4 ms | 100 % | 29.8 Hz |
| ghost | 99.9 Hz | 44 ms | 4.3 ms | 100 % | 29.8 Hz |
| thunderstrike | 99.7 Hz | 47 ms | 8.8 ms | 100 % | 29.8 Hz |

- Reopen test (`scripts/reopen_test.py`, `logs/reopen_1119.log`): the PX4 tab
  stopped and started five times per vehicle. 20 of 20 got PX4 data back, in 12
  to 14 s. Reopening is what locked the old adapters.
- Kernel log since boot: no message about either adapter beyond the attach
  lines. No USB event on either adapter during the session.
- LoRa during the soak: 5.26 poses per second from every peer on every vehicle,
  longest gap 0.38 s, RSSI -25 to -40 dBm.
- Map keyframes: 0.94 to 0.96 per second from every vehicle.
- Load: CPU 68 to 70 % busy, at least 3.3 GB memory free, hottest 66 C.
- Recording closed cleanly on all four (1.4 to 2.6 GB, left on the vehicles in
  `experiment_logs/bags/bench1119_a`).

## 3. Findings that are not about the adapters

### 3.1 thunderstrike: visual odometry does not hold on this bench

Standing still, thunderstrike's cuVSLAM pose stepped 25 times in the 15 min
soak (largest 4.5 m) and ended 11 m off; later it read 6.6 m below its true
height. delta and ghost did not move at all, buckshee by 0.07 m. PX4 kept a
valid position because the vision bridge flags each step as a reset.

- Its tracker sees few features: 25 to 70 per frame after a fresh start, 2 once
  it has drifted; the other three see 190 to 240. Its image is as bright and as
  contrasted as theirs and its IMU is as quiet.
- The scene in front of its camera is 0.21 m away (median depth); the others
  have 0.32, 0.44 and 0.82 m. 0.2 m is about the near limit of the camera.
  Most likely cause, not confirmed: it stands too close to something. Check:
  give it a clear view of half a metre or more and repeat.
- cuVSLAM re-picks its features every 60 s after a reset when it stands still
  (the feature count jumps up at that moment and decays in between). The pose
  steps come at those moments. The 21 h run of 2026-11-16 shows the same
  60 s pattern on delta, buckshee and thunderstrike.
- Separate from the above: thunderstrike's camera driver has depth alignment
  switched on (its own uncommitted setting; the other three have it off). It
  makes the frames reach cuVSLAM unevenly timed, gaps alternating around 38 and
  29 ms, 7.4 warnings per second in every session since 2026-10-27. Switching it
  off in the running driver stopped the warnings at once and for 20 min
  (`logs/ts_align_1119.log`), but the pose still stepped, so it is not the cause
  of the steps. Nothing in the flight stack reads the aligned images. The
  setting was put back to on after the test.

### 3.2 Frontier finder: lost map answers cost 10 s each

The frontier finder asks the mapper for the whole 35 x 35 x 3 m box once a
second. About 3 % of the answers never arrive, and it then waits out its 10 s
timeout before asking again. In every case checked (ghost, 32 of 32 today) the
mapper had written the answer 0.1 s after the request. Answers that do arrive
take 0.43 s (median), 2.6 s at most.

From the 21 h run of 2026-11-16 (delta and ghost agree): a gap of more than
10 s once every 2.2 min, 12.5 % of the time spent inside such gaps, 5.5 %
inside gaps over 20 s. So this is in the build as bench-tested on 11-16, and it
has not flown. The timeout (`esdf_timeout_s`, default 10 s in the node) is not
set in any launch file.

### 3.3 Mapper depth frames: not the frontier finder

Under the full stack ghost's mapper took 12.3 depth frames per second of 30
(the thermal study found 14 to 19). With the frontier finder stopped it took
11.7. So the map requests are not what costs the frames. Cause still open.

## 4. Not done

- No reboot or re-plug test of the port selection (the rule was tested on
  the two name orders in software only).
- No motion: hand check and flight are still to do.
- 15 W and 25 W thermal rows.

## 5. Files

- `logs/`: bring-up, reopen test, 15 min link soak, thunderstrike alignment test.
- `scripts/`: the probes used. `runprobe.py <script> [args] [-- drones]` runs one
  inside each vehicle's container; `fan.py` runs a shell command on each host.
  They read `credentials.env` through the console module.
