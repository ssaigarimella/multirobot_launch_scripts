# Field bring-up from the laptop

Short reference for a new chat. Run everything from the repo root, `~/multi-robot-coordination`.

The drones are 1 delta (192.168.0.40), 2 buckshee (.60), 3 ghost (.50) and 4 thunderstrike (.70), all on the TP-Link router. The drone password lives in the gitignored `credentials.env`; never put it anywhere else.

## Steps

1. **Internet to the drones** (after a laptop reboot; bench only, not needed for flying):
   ```bash
   ./bench_internet_laptop.sh
   ```

2. **Bring-up GUI.** This is the main entry point:
   ```bash
   ./console/fleet_console.py                 # all four listed
   ./console/fleet_console.py delta ghost     # pre-select drones
   ```
   For a drone reachable only on the wired port, prefix the IP override, for example `FLEET_IP_buckshee=192.168.0.125 ./console/fleet_console.py`.

   Press **BRING UP**. For each drone, in parallel, it runs:
   - USB check and device sync;
   - tab 2, the PX4 link;
   - tab 1, camera and cuVSLAM;
   - tabs 3 to 7: frontier finder, guard, planner, shared mapper, coordination and LoRa;
   - tab 8, Zenoh;
   - preflight, then the optional recording.

   Each row ends at **READY FOR TAKEOFF**. Red cells say what to do; click a cell to restart it, see its log, or open a terminal.

   The console never arms, lands, changes PX4 parameters or touches network settings. The pilot arms with the transmitter.

3. **After landing:** stop the recording first, then the stack.
   ```bash
   ./record_fleet.sh stop <run> delta ghost
   ./fleet_ctl stop
   ```

4. **Bring the bags to the laptop:**
   ```bash
   ./collect_bags.sh <run> delta ghost
   ```

## Without the GUI

These are what the console drives underneath:

```bash
./launch_fleet_tmux.sh delta ghost           # one tmux window per drone, tabs 1-8
./launch_fleet_tmux.sh --headless delta ghost
./fleet_ctl status | preflight | stop | collect
./record_fleet.sh start <run> figures delta ghost   # profiles: figures | diagnostic | full
./record_fleet.sh status <run> delta ghost
```

## Rules

- Start recording before takeoff; stop it before tearing down the stack.
- `fleet_ctl stop` does not stop a recording; `record_fleet.sh stop` does.
- Do not change drone WiFi or IP settings.
- Do not edit PX4 parameters without the user's approval.
