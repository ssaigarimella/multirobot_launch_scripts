# PROWL on a ROS 2 vehicle: what to implement

This is the implementation specification for a ROS 2 package `prowl` that runs the PROWL
coordination layer on a real multi-robot team, written from the algorithm as it is defined in
the paper (`~/prowl/main_prowl_v5.tex`, Sections IV to VIII) and as it is instantiated in the
simulator binary on this branch. Nothing here depends on ROS 1, on RACER's planner, or on the
hierarchical grid. The package consumes three things the vehicles already have:

1. an online 3D map with free / occupied / unknown classification and a way to ask for clearance
   from obstacles (the existing mapping layer),
2. a frontier extractor that produces candidate viewpoints (the existing frontier exploration),
3. a communication layer with a high-rate link (Wi-Fi) and a low-rate link (LoRa).

PROWL adds one feasibility primitive (the reachability certificate) and one behaviour (the
certified recovery cascade with conditional release, relocation strikes, a confined-start survey
and a termination rule). It sits between the frontier layer and the local planner; it does not
replace either. Everything the paper measured is in the cascade; the allocation-side certificate
use (exclusion and pricing) is specified in the supplementary material and was never enabled, so
it is not part of this port.

The document is organised as: (1) what PROWL is, in the form you must implement; (2) the package
layout and the four adapter interfaces to your stack; (3) the message set and the radio budget;
(4) parameters with the operating values; (5) the implementation order and test plan; (6) hardware
lessons from the simulator campaign and the ROS 1 flight work that you must not repeat.

---

## 1. The algorithm, stated for implementation

Notation: `delta` is the voxel size of your map (the campaign used 0.10 m). `idx(p)` is the voxel
index of a point. A voxel is *clear* when it is classified free and its distance to the nearest
voxel classified occupied is at least the inflation radius `r_inf` (vehicle radius plus margin).
Unknown voxels are never clear and never inflate: inflation applies to voxels *known* occupied.

### 1.1 Reachability certificate (Definition 1)

Maintained per robot, for the robot's own use only.

```
Certificate(p, map):
  root  = idx(p)                           # inserted unconditionally, even if not clear
  R     = {root}; queue = [root]
  while queue and |R| < B:
    v = queue.pop_front()
    for each of the 4 horizontal neighbours n of v (same z index as root):
      if n in R: continue
      if |n - root|_inf > L / delta: continue        # ring truncation, Chebyshev, in voxels
      if not clear(n): continue
      R.add(n); queue.push_back(n)
  return R
```

* Planar at the robot's height index: the vehicles fly at roughly constant altitude inside one
  storey. If your vehicles change altitude, run the fill at the current height index and refresh
  it on altitude change; do not make it 3D, the budget `B` is calibrated to room area.
* The root is inserted unconditionally on purpose: a vehicle hugging a wall sits in a voxel that
  fails the clearance test, and seeding only from clear voxels returns an empty certificate in
  exactly the confined geometry the certificate exists for.
* `|R| < B0` means the certificate **abstains**: it is treated as "no information", never as
  "nothing is reachable".
* Refresh on a timer at `f_R = 1 Hz` (the maintained certificate), and once more, fresh, at every
  cascade entry (the fresh certificate). Cost is `O(B)` per refresh, independent of map size:
  5.6 to 9.6 ms per call in the campaign for `B = 5000`; `B = 20000` costs 23 ms.
* Soundness (Theorem 1a): every member is joined to the robot by a polyline through centres of
  face-adjacent clear voxels that meets no known-occupied voxel. That, and only that, is what the
  cascade relies on. The certificate is deliberately incomplete: a target outside it may still be
  reachable, so "not certified" is never used as proof of infeasibility.

### 1.2 Tasks, assignment, unclaimed set

PROWL's cascade is defined over three sets and is agnostic to how they are produced:

* `A_i`: the tasks robot `i` currently owns (its assignment from whatever allocator you run).
* `Q`: the active tasks no robot owns in `i`'s replicated view of the team (the unclaimed set).
* `F`: the frontier viewpoints currently known to `i` (from your frontier layer).

Recommendation for your stack: make **tasks = frontier clusters**, keyed by a canonical id that
every robot can compute from the shared map without agreement: the cluster centroid quantised
to a coarse key grid (the simulator's consensus allocator does this with `cbba_key_res`; 0.5 m
works). Two robots that see the same cluster derive the same key; a key is 3 x int16 = 6 bytes
on the radio. This is the form PROWL takes on the consensus-based allocator in Section VI-F of the
paper, and it needs neither RACER's hierarchical grid nor its pairwise exchange. Each task carries
a representative point `c_g` (the centroid) and an unknown-volume count `u_g` if your map can give
it cheaply; if it cannot, the robot's total unknown count inside the exploration box is enough
(that is what the consensus instantiation uses).

If you keep a pairwise-exchange allocator of RACER's kind, two more mechanisms apply; they are
specified in Section 1.7 below and are otherwise optional.

### 1.3 Cascade entry conditions

Enter the cascade, throttled to 2 Hz, on any of:

1. more than five consecutive planning failures toward the allocated work;
2. the state machine is about to idle because no frontier remains in `A_i`;
3. the state machine is about to idle because the goal was reached while unknown volume remains.

Two idle paths in the simulator binary bypass the cascade and are artifacts of RACER's state
machine, not of PROWL: the escape after more than 30 consecutive planning failures (idles without
release) and the finish at the first planning trigger when the frontier set is empty. Do not
reproduce them. On a real vehicle a planner that fails 30 times in a row should hold position and
raise an operator alarm, keeping its ownership so that peers see the work as claimed.

### 1.4 The cascade (Algorithm 1), what each entry returns

```
Cascade(p, map, R_maint, A, Q, F, kappa, z):
  R' = Certificate(p, map)                           # fresh
  # Stage 1: local certified frontier
  V = { v in F : idx(v) in R' }
  if V nonempty:
    q = argmin_{v in V} |v - p|
    if Plan(p, q) succeeds: release(A); return TARGET(q)
    return FAIL                                      # transient: keep A, retry allocation
  # Stage 2: stale-certificate probe. Input is empty in PROWL. Skip.
  # Stage 3: certified relocation
  if Q nonempty:
    g* = argmin_{g in Q} d(c_g, p) * (1 + omega * n_near(g))     # n_near = peers within R_a of c_g
    if unknown_resolved_since_reset > Delta_V: kappa = 0; reset baseline
    if |c_g* - z| < zeta: kappa += 1 else kappa = 0
    z = c_g*
    if kappa >= kappa_max: release(A); return IDLE   # strike exhaustion
    q = CertifiedPrefix(p, c_g*, R_maint)
    if q defined and Plan(p, q) succeeds: release(A); return TARGET(q)
  release(A); return IDLE
```

`Plan(p, q)` is your local planner. A target returned by Stage 1 is, by Theorem 1a, joined to the
robot through observed clear space at its height, so a planner failure there means dynamics, the
viewpoint's height or yaw, or a map change since the fill; that is why Stage 1 returns FAIL and
keeps the assignment instead of falling through to relocation.

Stage 1 needs no peer contact. It is what keeps a robot productive when the radio is down.

### 1.5 Certified prefix (Theorem 3)

```
CertifiedPrefix(p, c, R):
  ray = Bresenham voxels from idx(p) toward idx(c), in the horizontal plane at p's height
  if ray[0] not in R: return undefined
  k* = largest k with ray[0..k] all in R
  if k* == 0: return undefined                       # degenerate prefix
  return centre of ray[k*]
```

It returns an explicit waypoint whose path is known to be collision-free against the map the
maintained certificate was built from (at most `1/f_R` old) and monotone toward the relocation
target. It stops at the first voxel outside the certificate; it does not search for re-entry. That
conservatism is deliberate: it removes the failure of sampled-ray selection, which can return a
sample beyond an untraversed wall.

### 1.6 Conditional release (Proposition 5)

`release(A)` clears the robot's ownership of every task in `A` in its own state and nothing else:
it does not mark tasks complete and does not deactivate them. It runs only when a stage returns a
target or when the cascade returns IDLE, never on a FAIL. A released task becomes unclaimed in the
next replicated state message and enters every peer's `Q`.

The legacy behaviour, releasing on entry before the outcome is known, is the thing that made a
robot surrender its cells and retry from nothing; do not do it.

### 1.7 Pairwise exchange only: domain-consistent acceptance and partner rotation

Skip this section if your allocator is not a bilateral task exchange.

* **Acceptance (Proposition 2):** when robot `i` proposes a partition `(P_i, P_j)` of
  `U = A_i ∪ A_j ∪ M` (`M` = unallocated tasks in the proposer's view), the responder must compare
  its cost against the incumbent extended to the same domain, `C(A_i) + C(A_j ∪ M)`, not against
  `C(A_i) + C(A_j)`. Accept when `C(proposal) <= C(extended incumbent) + epsilon`. Comparing
  against the unextended incumbent rejects every proposal once absorbing `M` costs more than the
  slack plus the incumbent's suboptimality, which is exactly the orphaned-cell-behind-a-wall case.
* **Rotation (Proposition 3):** keep a *local* ledger of the last attempt time per partner that
  replicated peer state cannot overwrite; a partner is ineligible for `tau_p` after an attempt;
  the proposer self-throttles at `tau_a`; choose `tau_p >= k * tau_a` for `k` = number of partners
  a proposer can have. Only the lower-indexed robot of a pair proposes.

### 1.8 Confined-start survey

At launch, after the first frontier update finds at least one frontier, if the maintained
certificate is below `B0`: execute four yaw increments of about 1.7 rad, each with a short
translation (0.3 to 0.5 m), through the local planner. A strictly in-place rotation is a
degenerate reference for a trajectory generator; the translation is what makes each step
plannable. The sweep ends on completion or at the first unplannable step. Its only purpose is to
raise the certificate above `B0`. A robot whose first frontier update finds nothing does not
survey; see Section 6 on what to do instead on hardware.

### 1.9 Termination (Equation 6)

A robot finishes when it is back at its start position and the unknown volume summed over all
active tasks is at or below `theta`. Do not filter the sum through a relevance predicate (minimum
unknown count, or "contains a frontier"); Proposition 7 shows that bounds the residual only by the
number of active tasks. Note also that `theta` must be at least the environment's unresolvable
unknown volume or the rule never fires; in the campaign it never fired at `theta = 10` voxels, and
every trial ended on the time budget. On hardware you will end on battery, on a coverage target
set by the operator, or on the empty-frontier condition; implement the rule but do not depend on
it.

### 1.10 Ownership is soft state

Ownership is replicated without lock or lease. Each robot broadcasts its owned task ids with a
stamp; a receiver keeps, per task, the most recent claim it has heard. Duplicate ownership is
bounded by de-duplication on receipt (a task claimed by two robots goes to the more recent stamp;
ties to the lower id) and by the fact that a robot that adopts a cascade target releases first.
Under partition two robots can hold the same task until the link returns; the campaign's
connectivity study measured this and PROWL's Stage 1 keeps both productive meanwhile.

---

## 2. Package layout and adapter interfaces

```
prowl/                        ament_cmake, C++17, rclcpp (the certificate and prefix are hot loops;
                              the state machine can be rclpy if you prefer, but keep the fill in C++)
  include/prowl/
    map_interface.hpp         adapter to your map
    frontier_interface.hpp    adapter to your frontier layer
    planner_interface.hpp     adapter to your local planner
    comms_interface.hpp       adapter to your radios
    certificate.hpp           Section 1.1 and 1.5, pure functions over MapInterface
    cascade.hpp               Section 1.4 and 1.6, pure function over the adapters
    ledger.hpp                attempt ledger and ownership table (Sections 1.7, 1.10)
  src/
    certificate_node.cpp      1 Hz maintained certificate, publishes size + optional debug cloud
    coordinator_node.cpp      state machine, cascade, survey, termination, ownership
    comms_bridge_node.cpp     serialises prowl_interfaces msgs onto Wi-Fi / LoRa and back
    adapters/<your_stack>/    the four adapters, one implementation per vehicle stack
  test/                       gtest, see Section 5
prowl_interfaces/             msg only, see Section 3
```

Build the core against the four interfaces, not against your map or planner types. The
simulator binary could not be ported because RACER's planner, grid and FSM are one object; keep
that mistake out of the ROS 2 package.

### 2.1 MapInterface (your mapping layer)

```cpp
struct MapInterface {
  virtual double voxel_size() const = 0;                       // delta
  virtual Eigen::Vector3i index(const Eigen::Vector3d& p) const = 0;
  virtual Eigen::Vector3d center(const Eigen::Vector3i& v) const = 0;
  virtual bool inside_box(const Eigen::Vector3i& v) const = 0; // exploration box
  virtual Occ state(const Eigen::Vector3i& v) const = 0;       // FREE, OCCUPIED, UNKNOWN
  virtual bool clear(const Eigen::Vector3i& v) const = 0;      // FREE and dist to known OCC >= r_inf
  virtual long unknown_count_in_box() const = 0;               // for Delta_V and termination
  virtual long unknown_count_near(const Eigen::Vector3d& c, double r) const = 0; // optional, u_g
  virtual uint64_t version() const = 0;                        // increments on every map update
};
```

`clear()` is the whole coupling to your map. If your map keeps a distance field (ESDF / TSDF),
it is one lookup. If it keeps occupancy only, pre-inflate known-occupied voxels by `r_inf` once
per map update and test membership; do not raycast per query. The flood fill issues up to `4B`
`clear()` calls per refresh, so keep it under a microsecond.

### 2.2 FrontierInterface (your frontier layer)

```cpp
struct Frontier { TaskKey key; Eigen::Vector3d centroid; std::vector<Viewpoint> viewpoints; long unknown; };
struct FrontierInterface {
  virtual const std::vector<Frontier>& frontiers() const = 0;  // current clusters, with viewpoints
  virtual uint64_t version() const = 0;
};
```

Stage 1 tests viewpoint positions against the fresh certificate at the robot's height index;
viewpoints at a different height are projected to that index for the test and planned to at their
own height. Clusters below `c_min` unknown voxels are dropped (the frontier layer may already do
this).

### 2.3 PlannerInterface (your local planner)

```cpp
struct PlanResult { bool ok; std::string reason; };
struct PlannerInterface {
  virtual PlanResult plan_to(const Eigen::Vector3d& goal, std::optional<double> yaw) = 0;  // blocking, bounded
  virtual bool goal_reached() const = 0;
  virtual void hold() = 0;                                     // stop in place, keep ownership
};
```

The cascade needs a synchronous success/failure answer; wrap an action client with a timeout if
your planner is an action server. Count consecutive failures in the coordinator, not in the
planner. A plan that succeeds but produces a path of fewer than three waypoints (goal at the
start) is "goal reached", not a plan; the simulator's crash fix (`short_path_guard`) exists because
RACER aborted on that input.

### 2.4 CommsInterface (your Wi-Fi and LoRa)

```cpp
struct CommsInterface {
  virtual void send_state(const RobotState&) = 0;              // low-rate link, broadcast
  virtual void send_proposal(const Proposal&, int to) = 0;     // high-rate link, unicast (if 1.7 applies)
  virtual void send_response(const ProposalResponse&, int to) = 0;
  virtual void set_state_callback(std::function<void(const RobotState&)>) = 0;
  virtual std::vector<int> peers_in_contact(double max_age_s) const = 0;
};
```

Map sharing stays entirely in your existing mapping layer on Wi-Fi. PROWL never sends map data.

---

## 3. Message set and radio budget

`prowl_interfaces` (ROS 2 `.msg`), mirroring the simulator's replicated state but sized for LoRa:

```
RobotState.msg            # broadcast on the low-rate link, 1 Hz (0.5 Hz is acceptable)
  uint8   robot_id
  uint32  stamp_ms                   # robot clock, monotone; peers compare only differences
  int16[3] pos_cm                    # position in the shared frame, centimetres
  int8    yaw_deg_div2
  uint8   state                      # IDLE, PLAN, EXEC, SURVEY, FINISH, HOLD
  uint16  cert_size                  # |R|, for peers' crowding and for the operator
  TaskKey[] owned                    # A_i, canonical keys, 6 B each (3 x int16, key-grid index)
  uint32  last_release_ms            # lets peers order a release against a stale claim

TaskKey.msg
  int16[3] k

Proposal.msg / ProposalResponse.msg     # only if Section 1.7 applies; high-rate link, unicast
  uint8 from, to; uint32 stamp_ms; TaskKey[] to_from; TaskKey[] to_to
  uint8 from, to; uint32 stamp_ms; uint8 status
```

Byte budget per `RobotState` with `n` owned tasks: `14 + 6n` bytes, so 20 tasks is 134 bytes and
fits one LoRa frame (payload limit 222 to 255 bytes depending on region and spreading factor).
At SF7 / 125 kHz the air rate is about 5.5 kbit/s; four robots at 1 Hz and 134 bytes use roughly
4.3 kbit/s of air time before preamble and duty-cycle limits, which is too close. Budget it as:

| link | what | rate | notes |
|---|---|---|---|
| LoRa | `RobotState` | 0.5 Hz per robot | ownership, pose, cert size; cap `owned` at 16 keys, send the rest in the next frame |
| Wi-Fi | `RobotState` | 2 to 5 Hz per robot | same message, DDS multicast or your existing transport |
| Wi-Fi | `Proposal` / `ProposalResponse` | on demand | only with a pairwise-exchange allocator |
| Wi-Fi | map fragments | existing | not PROWL's |

A receiver merges both links by stamp and ignores the older copy. If the Wi-Fi link is up, the
LoRa copy is redundant; if it is down, ownership and position still propagate at 0.5 Hz, which is
what Stage 3's crowding term and the unclaimed set need. Stage 1 needs nothing from the radio.

The simulator's `DroneState` carried a `recent_attempt_time`; keep the attempt ledger local
(Section 1.7) and do not replicate it.

---

## 4. Parameters

Operating values from the campaign (supplementary Table S6); all held fixed across environments.

| parameter | meaning | value |
|---|---|---|
| `delta` | voxel size | 0.10 m (your map's) |
| `r_inf` | inflation radius for `clear()` | vehicle radius + margin (sim: map inflation) |
| `L` | certificate ring radius | 15.0 m |
| `B` | certificate expansion budget | 5000 voxels (= 50 m^2 at 0.1 m) |
| `B0` | abstention threshold | 400 voxels |
| `f_R` | certificate refresh rate | 1 Hz |
| `fail_enter` | consecutive plan failures before cascade | 5 |
| `cascade_rate` | cascade throttle | 2 Hz |
| `omega` | relocation crowding weight | 0.5 |
| `R_a` | relocation crowding radius | 8.0 m |
| `kappa_max` | relocation strike budget | 3 |
| `zeta` | same-region radius for strikes | 2.0 m |
| `Delta_V` | unknown volume resolved that resets strikes | 2000 voxels (2 m^3) |
| `theta` | termination threshold | 10 voxels |
| `c_min` | frontier cluster minimum | 100 voxels |
| `epsilon` | acceptance slack (pairwise exchange only) | 0.1 |
| `tau_a`, `tau_p` | proposer throttle, partner exclusion (pairwise only) | 0.1 s, 0.5 s |
| `key_res` | task key quantisation | 0.5 m (your choice) |

`B` binds and `L` does not: at these values the planar fill caps the certificate at 50 m^2 and
the ring would need an eighteen-fold larger budget to matter. Certificates averaged 91 percent of
`B` in the campaign. If your rooms are larger than 50 m^2 and you want the certificate to span
them, raise `B` and accept the linear cost; `B = 20000` was tested and changed the outcome by
-4 percent, not significantly.

Declare every one of these as a ROS 2 parameter with the value above as default and dump the
resolved set to the flight log at startup. The campaign reads its parameters from the runtime
dump, not from source defaults; do the same so that a flight is reproducible from its log.

---

## 5. Implementation order and tests

Build it in this order; each step has a test that does not need a vehicle.

1. **`certificate.hpp`** against a fake `MapInterface` (a hand-built occupancy array).
   gtest: soundness (every member has a four-connected path of clear voxels to the root), ring and
   budget truncation, unconditional root inside the inflation band, abstention below `B0`,
   refresh cost under 10 ms at `B = 5000` on the Orin.
2. **`CertifiedPrefix`**: waypoint lies in the certificate, path is monotone toward the target,
   undefined when the root's ray leaves the certificate at step 1.
3. **Cascade as a pure function** with scripted inputs: Stage 1 FAIL keeps `A`; TARGET and IDLE
   release; strike counter increments within `zeta`, resets on target change and on `Delta_V`;
   strike exhaustion returns IDLE after `kappa_max`.
4. **Ownership table and ledger**: duplicate claim resolution by stamp then id; release ordering
   against a stale claim; attempt ledger not overwritten by received state.
5. **Adapters for your stack**, one at a time, each with a bag-replay test: map adapter against a
   recorded map (check `clear()` against your ESDF), frontier adapter against recorded clusters,
   planner adapter against the planner in SITL.
6. **Comms bridge**: loopback on one machine, then two machines on Wi-Fi, then LoRa only (Wi-Fi
   disabled) with the 0.5 Hz state budget; confirm ownership converges within three frames.
7. **SITL, one vehicle**: confined start triggers the survey; certificate exceeds `B0` after it.
8. **SITL, two vehicles**: force a Stage 3 relocation by giving one vehicle an unreachable task;
   verify release, the peer's `Q` gains the task, the certified waypoint is inside the certificate.
9. **Flights**: one, then two, then four. Log per cascade entry: stage, outcome, certificate size,
   target, planner reason. The paper's flight figure needs certificate size over time per vehicle;
   record it from the start.

Log the things the campaign scored: per-robot distance (deadlock = under 5 m over the trial),
coverage of ground-truth free volume if you have a ground-truth map of the arena, cascade entries
by stage and outcome, releases, strike exhaustions, duplicate-ownership episodes.

---

## 6. Hardware lessons you must carry over

From the simulator campaign (Phases 17 to 21) and the ROS 1 PX4 flight work on
`origin/ekansh/hardware` (adaptation layer, launch files, HARDWARE_LOG.md). These are behaviours,
not code to port.

* **A planner that fails on a degenerate input must not take the process down.** The campaign's
  largest "deadlock" count in the original run was a planner abort on a one-point path; 354 of
  1,168 baseline robots died that way before the fix. In ROS 2, every planner call runs behind a
  timeout and a result code; no assertion in a hot loop.
* **Never share planner state with a drawing thread.** The last crash site in the campaign was a
  visualisation thread reading the trajectory while the planner rewrote it. Publish a copy.
* **Grid or task indexing must be checked against the container size** before any write; the one
  four-robot segfault in the campaign was an off-by-one in task-grid dimensions on one map. With
  frontier-keyed tasks you have no grid, which is one reason to prefer them.
* **Time stamps across robots**: compare only differences of each robot's own clock, or sync
  clocks; the simulator shared one clock and that hid nothing on hardware either, but LoRa frames
  arrive seconds late and a stale claim must not overwrite a fresh release (`last_release_ms`).
* **Start-up on a real vehicle**: the first frontier update can find nothing (zero-depth pixels,
  a wall at the lens). The ROS 1 flight layer added a trigger retry (re-check for a frontier for
  a few seconds before finishing), a start escape, a depth-invalid filter and a body-free seed;
  the survey of Section 1.8 is reached only if a frontier exists, so implement the retry first.
* **Cascade goal guard**: a Stage 1 or Stage 3 target within the goal-reached radius of the
  vehicle, or a zero-length plan, re-enters the same branch on the next tick. Treat it as goal
  reached and fall through to the next entry condition.
* **Idle on hardware means hover and hold ownership**, with an operator alarm, not land. The
  simulator's forced-idle escape kept ownership for that reason.
* **Reduced connectivity is the normal case**, not a fault: PROWL's connectivity study found
  the 10 m link made no measurable difference to coverage or deadlock, because Stage 1 does not
  need the radio. Design the LoRa budget for ownership and position only.

---

## 7. What is deliberately not in this port

* The hierarchical grid, the routing solver and RACER's pairwise exchange. If you want them, they
  are the host allocator, not PROWL, and they are the expensive part (the routing solve is 14
  percent of a core on E3).
* Allocation-side certificate use: cell certification, exclusion, sentinel pricing, the stale-
  certificate probe (Stage 2). Specified in the supplementary material, never enabled, no
  evidence.
* The confined-start survey as a stand-alone mechanism: it was only evaluated with the cascade.
* Any simulator-specific flag in `single_drone_planner.xml` under `prowl/*` that is not in
  Section 4; those are campaign instrumentation and ablation switches.
