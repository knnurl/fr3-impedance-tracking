# fr3_teleop

Quest 2 teleoperation on the [impedance controller](../fr3_mating_controllers/):
the right controller's motion drives the controller's equilibrium, through a
clutch, so the arm follows the hand, in position and orientation, while the
grip is held. The trigger opens and closes the Franka Hand. Position,
orientation and the gripper have run on the arm with a Quest 2 over USB. The
newer controls (speed levels, base-z moves, the push cap, contact
vibration) have been tested against the mock cell and the tests only.

![The panel's TELEOP window](../docs/images/teleop_window.png)

The cell panel's TELEOP window opens with a session: live numbers, contact
force against the push cap, the session and force settings, the joints, and
a side bar with both camera views.

```
Quest Browser page --WebSocket--> xr_bridge --XrInput--> teleop_node --equilibrium--> controller
       ^                              |                       |
       +----------- vibration --------+<--- ~/feedback -------+
```

## Run it

Over USB, with the Quest in developer mode:

```bash
ros2 run fr3_teleop quest_usb.sh --awake   # map the ports; keep the headset awake on its stand
ros2 run fr3_teleop xr_bridge              # serves the page, takes its frames
```

Then open `http://localhost:8080` in the Quest Browser and enter VR. The page
reaches the PC through `adb reverse`, so it loads from `localhost`, which
WebXR accepts as a secure context. `quest_usb.sh --off` undoes the port maps
and the proximity override. `teleop_node` is started by the cell (its
`~/start_teleop` is the panel's TELEOP button).

Without developer mode (no adb), over Wi-Fi, on a private network only (a
phone hotspot both join, not a campus network). WebXR treats only localhost as
secure over plain http, so the bridge serves https and wss with a self-signed
certificate:

```bash
mkdir -p ~/.config/fr3_teleop/tls && cd ~/.config/fr3_teleop/tls
openssl req -x509 -newkey rsa:2048 -nodes -days 365 -subj "/CN=fr3-teleop" \
  -addext "subjectAltName=IP:<PC address>" -keyout key.pem -out cert.pem
ros2 run fr3_teleop xr_bridge --ros-args -p host:=<PC address> \
  -p tls_cert:=$HOME/.config/fr3_teleop/tls/cert.pem -p tls_key:=$HOME/.config/fr3_teleop/tls/key.pem
# or the whole cell, which starts the bridge with them:
fr3_cell xr_host:=<PC address> xr_tls_cert:=$HOME/.config/fr3_teleop/tls/cert.pem \
  xr_tls_key:=$HOME/.config/fr3_teleop/tls/key.pem
```

Open `https://<PC address>:8080` and accept the certificate warning once. With
no adb there is no `--awake`: cover the proximity sensor with opaque tape, or
wear the headset (Enter AR shows the room).

The first time with a headset and the arm: [docs/teleop_bringup.md](../docs/teleop_bringup.md),
the stages and what each must show.

## The numbers: `teleop_metrics`

```bash
ros2 run fr3_teleop teleop_metrics BAG [--state state_*.csv] [--still T0 T1]
```

Reads a bag REC wrote and writes `BAG_metrics/report.md` with two plots:

- **The link:** rate, gaps (and whether the headset or the link made the
  worst one), lost frames, round trip.
- **Tracking noise:** on still stretches, split into noise (what a smoothing
  filter would remove) and drift.
- **The arm:** its delay behind the target, how far the target led it, what
  the limits cut (from `~/target_raw`).
- **Stopping:** every fault, with the arm's travel after it, and for a
  stale-input fault since the last headset frame.
- **The FCI:** its control_command_success_rate. With `--state` (the 1 kHz
  CSV from `fr3_tracking`'s `state_recorder`), also the arm at 1 kHz and the
  robot-time gaps between state rows.

## The page (`web/`)

![The page while streaming](../docs/images/teleop_page.png)

Plain HTML, CSS and JavaScript, served by `xr_bridge`; no build step and
nothing fetched from the internet.

- **Before VR** it shows what is wrong, first problem first (not a secure
  page, no headset, bridge not reachable, another page took over), and the
  steps to drive. **Enter VR** starts an immersive session on the `local`
  space; **Enter passthrough** appears when the headset offers it.
- **In VR** it sends one frame per XR frame: the right controller's grip pose
  (an emulated pose goes as untracked), every button and axis, a press count
  with the node's grip hysteresis (0.6 / 0.3), the recentre count, the
  session's visibility and its last round trip. A frame is skipped, not
  queued, when the socket is backed up; the bridge counts it as lost.
  The headset shows the state as a dim colour (clear in passthrough).
- **Feedback** plays on the right controller, a pattern per event: two
  ticks to start the +X drag, one tick for the next drag, three rising ticks
  when calibrated, one long buzz for a rejected drag, a light click on engage
  and a fainter one on release, a long double buzz for a fault, a buzz for a
  clamp, and one very long buzz when TELEOP ends. A new event cuts the
  previous pattern short.
- **Reconnects** by itself (250 ms, doubling to 4 s), except after another
  page took over, which needs **Reconnect**.
- `?ws=PORT` points it at a bridge on another WebSocket port.

The rules are in `page_logic.js` (pure, tested in node); `app.js` wires them
to the DOM, the socket and WebXR.

## `xr_bridge`

- **One frame per XR frame** from the page (the protocol is in
  [`fr3_teleop_bridge/protocol.py`](fr3_teleop_bridge/protocol.py)), stamped on
  arrival and published as `XrInput` on `/teleop_bridge/xr_input`: the grip
  pose, every button and axis, the XR session id, the frame counter and the
  headset's frame time. A frame that fails any check is dropped whole.
- **An echo per frame**, so the page times the round trip on its own clock
  and reports it back.
- **`/teleop_bridge/link`** once a second: rate, gaps, frames lost before
  the bridge, round trip and one-way estimate, rejected frames. These are the
  numbers M1 asks for.
- **Feedback to the hand:** `teleop_node`'s `~/feedback` events go to the
  page, which plays them on the controller, and its `~/haptic` level goes
  as `{"type": "contact", "level": 0-1}`: a steady buzz on the right
  controller, harder the harder the arm presses, never over an event.
- **Loopback by default** (`host` 127.0.0.1) and **one page at a time**: a
  newer page replaces the old one, which is told and closed. Any other `host`
  logs a warning: anyone who can reach it can feed the teleop node.
- **https and wss** when `tls_cert` and `tls_key` are both given (one without
  the other refuses to start), for the Wi-Fi route above.

Parameters: `host`, `ws_port` (8765), `http_port` (8080), `web_dir` (the
installed `web/`), `feedback_topic`, `tls_cert`, `tls_key`. The ports must match `quest_usb.sh`
(`PAGE_PORT`, `WS_PORT`). The installed `xr_bridge` is a copy, not a symlink:
rebuild after editing `scripts/xr_bridge.py`. Tested with `websockets` 16.0;
the handler also takes the extra argument that versions before 10.1 pass.

## `teleop_node`

- **Idle until asked.** It publishes nothing until `~/start_teleop`.
- **START refuses** without fresh, tracked, visible headset input, with the
  grip held, in float mode, with the arm outside the box or its pose not
  finite, while TRACK or a grip sequence runs, and at gains friction would
  stall: when `teleop_friction_n` / the softest `k_pos_tool` axis is over
  half the lead cap (the controller's own 150 N/m and the soft preset fail;
  commission passes), or `teleop_friction_nm` / the softest `k_rot_tool`
  axis over half the 15 deg turn cap.
- **Calibration first.** Drag the controller about 20 cm along the robot's
  +X, then about 20 cm to its left and up. The first drag finds the headset's
  yaw; the second checks it, and catches a mirrored axis.
- **Clutch.** While the grip is held, the target is the last pose sent plus
  the hand's motion since the press, scaled by `teleop_scale`, and turned by
  the hand's turn since the press, about the base's axes through the TCP,
  scaled by `teleop_rot_scale`. **A clicked** (released within
  `teleop_a_hold_s`, 0.4 s) toggles a rotation lock: locked, the tool keeps
  its orientation and only moves. **A held** past that locks the
  translation until it is released: the hand only turns the tool, about a
  pivot `teleop_pivot_m` along the tool's z from the TCP (0 = the TCP; the
  panel's TELEOP window sets it, live, and a new value counts from the next grip
  release). Each lock change re-anchors, so nothing jumps. While A is held
  each `k_pos_tool` axis is raised to at least `teleop_lock_k_pos` (1500
  N/m), so friction leaves the TCP about a fifth as far off; the operator's
  stiffness is back at the release, a fault or STOP. **B** toggles fine mode, `teleop_fine_scale` (0.125, a quarter) in place of
  `teleop_scale`, re-anchoring the same way.
- **The elbow on the right stick's x.** Past `teleop_stick_deadband` (0.2),
  and only while the push is mostly sideways (the y axis is the speed's), it
  is a swivel rate up to `teleop_swivel_max_rps` (1.35 rad/s, right positive),
  sent to the controller's `~/swivel_rate` every tick, zero included: the
  elbow swings round the shoulder-to-wrist line with the tool held
  ([docs/controller.md](../docs/controller.md)).
- **The left controller.** Its stick nudges the tool, right grip held or
  not: y along the tool's own z (up to `teleop_nudge_max_mps`, 0.02 m/s; up
  backs it away from the fingertips), x a twist about that z (up to
  `teleop_twist_max_rps`, 0.3 rad/s), through every limit and the joint-limit
  veto; with the right grip held it adds to the hand's motion. With the
  **left grip** held, y moves along the base's z instead (up is up, whatever
  the tool's tilt), and x jogs the Franka Hand: one short move at a
  time from where the fingers are (right opens), up to
  `teleop_gripper_jog_step_m` (10 mm) in proportion to the push, the next
  when the last has finished. Nothing queues: at rest only the step in
  flight finishes. Never a cancel: the Hand takes over a second to honour
  one. A move that ends short (a part) holds the fingers until the stick
  has rested. A jog is a move, not a grasp; the trigger's next press grasps.
  With the right grip released, when the left stick comes back to rest the
  held pose is set where the arm got to (and the wrist's twist), so the
  spring's stretch behind a moving target does not play out as overshoot.
  **Y** asks the panel for an EPISODE click on `~/episode_toggle`; the panel
  answers EPISODE_STARTED, EPISODE_STOPPED or EPISODE_REFUSED on `~/feedback`.
- A lost right controller buzzes it only while driving or calibrating; in
  READY it is said on the panel only.
- The sticks and buttons count in READY and ENGAGED only. A stale, late or
  hidden frame stops them, and after one each must be back at rest first. A
  lost right controller holds the arm but leaves the left stick and the elbow
  working.
- **Speed on the right stick.** Each flick up or down steps the controller's
  slew one level of `teleop_speed_levels_mps` (0.05, 0.10, 0.15, 0.20, 0.30;
  at most 0.30, the controller's cap), from START's `teleop_setpoint_slew_mps`
  (0.10, one of them). Held, the stick steps again every
  `teleop_speed_repeat_s` (0.4 s); at an end it buzzes once per push, not per
  repeat. Rotation follows in proportion up to the controller's 1.0 rad/s. Every
  START begins at 0.10 and in normal mode. The node sets the slew without
  waiting, and STOP waits for a change in flight before it restores the gains.
- **Holds by itself** on stale, late, resent or hidden input, a tracking
  jump, a lost controller, a recentre or a new XR session (both mean
  calibrate again), a stale robot state, a joint near its stop, or a
  controller that turns faster than a hand can (a tracking flip). A hold
  publishes where the arm is, in the commanded orientation unless the wrist
  lags it by more than 1.5 x its friction band (`teleop_friction_nm` /
  `k_rot`), when it takes the wrist's own: a turning wrist stops, and a
  wrist resting within friction of its target never ratchets. After a
  fault, release the grip (and the trigger and A) before pressing again.
- **Clamps** the target into the workspace box and above the floor, then to
  60 mm ahead of the arm, so the lead bound holds wherever the arm is. What
  the box cuts off is dropped from the mapping: backing the hand off a wall
  moves the arm at once. What the lead cap cuts is kept, so the arm catches
  up with a fast hand. The orientation is the same: cut to the tilt and
  twist box around START's orientation (`teleop_max_tilt_rad`,
  `teleop_max_twist_rad`; dropped from the mapping; the cell sets both to pi,
  which is no box), then to 15 deg from the wrist (`teleop_max_lead_rad`;
  kept). The joint-limit guard is what stops a large turn.
- **Caps the push** (`teleop_max_push_n`, 15 N; 0 = off): the target is
  pulled back toward the arm until the controller's spring force there,
  |K (target - arm)| on the target's tool axes, is at most the cap, so the
  arm never presses into anything harder than that however far the hand
  goes. K is the stiffness in force, the A-hold's from the moment it is
  asked until the controller confirms the soft one. The cut is kept in the
  mapping, as the lead cut is. `teleop_push_fine_only` limits it to fine
  mode and A held. The cap bounds a steady press, not an impact: that is
  set by how fast the arm arrives.
- **Feels and guards the contact force:** the robot's estimate of the
  external force (`o_f_ext_hat_k`, the arm's push on the world), low-passed
  at 10 Hz and zeroed at START and after each gripper result. `~/haptic`
  carries 0 to 1 (from `teleop_haptic_from_n`, 5 N, to the cap) at 20 Hz
  while there is any. With `teleop_force_stop_n` set (0 = off; 10-38 N),
  a force over it while driving (ENGAGED or a nudge) holds the arm and
  drops the clutch as a fault: an impact, or a link touching something.
  In READY with nothing driven it stays quiet. The four force parameters
  are live: the panel's TELEOP window changes them mid-session.
- **Stops by itself** and restores the gains on buzz, when the controller
  leaves ACTIVE, and on shutdown. If TRACK or a grip sequence starts during
  a session (from the command line; the panel prevents it), it stops at
  once, publishing nothing and leaving the gains to that node.
- **The trigger toggles the Franka Hand**, released or engaged: a press
  closes an open Hand (`franka_gripper`'s grasp at width 0 with a wide
  epsilon, so any part counts; 20 N) and opens a closed one. The Hand's
  width at START says which it is; an unknown width counts as closed and
  START opens the Hand, so shut fingers never run into a part, and the first
  press closes it. One goal at a time: a newer press cancels the one in
  flight. STOP, a buzz stop, the controller leaving ACTIVE and a yield
  cancel a goal in flight, which stops the fingers where they are: only a
  press, or START with the width unknown, opens the Hand. A press while
  calibrating or on a faulty frame does nothing. The results come back as feedback: closed,
  closed on nothing (under 3 mm), open, failed.
- **`~/feedback`** carries each event for the operator's hand, and
  **`~/status`** carries the state for the panel (with `lead_mm`,
  `rot_lead_deg`, `rotation` on or locked, `gripper` and `width_mm`,
  `force_n`, and `push_cap_n`, the cap cutting now).
- **`~/target_raw`** is where the hand asked the arm to go each tick, before
  the box and the lead cap cut it, published beside the equilibrium while
  engaged. It is for the record only: REC bags it, and `teleop_metrics`
  compares it with the equilibrium and the arm.

Every `teleop_*` key, and the shared floor and joint limits, come from
`fr3_cell/config/fr3_params.yaml`; a missing or out-of-range value stops the
node with its name.

## Tests

- `test/test_teleop_law.cpp`: the law (frames, calibration, clutch, input
  checks, clamps, events).
- `test/test_bridge_protocol.py`: frame parsing and the link numbers.
- `test/bridge_smoke.py`: a scripted page through the real `xr_bridge` into
  the real `teleop_node` (DDS domain 89).
- `test/teleop_smoke.py`: the real `teleop_node` in a fake cell with a fake
  headset (DDS domain 86). The fake arm rests up to F/k short of the
  target (Coulomb friction, 6.5 N); faults are injected mid-move and judged
  by the arm. It has no spring lag, so its coast numbers are the node's
  decisions, not the real arm's stopping distance.
- `test/test_teleop_metrics.py`: each number against data whose answer is
  known, and a whole bag written with rosbag2 and read back through the
  command line.
- `test/test_page_logic.js`: the page's pure logic, in node.
- `test/test_page_contract.py`: frames the page builds pass the bridge's
  parser, and the bridge's messages pass the page's.
- `test/page_smoke.py`: the real page in headless Chromium with a fake
  WebXR headset, through the real `xr_bridge` (DDS domain 90). `--shots DIR`
  saves screenshots. It needs Python Playwright
  (`pip install playwright && python3 -m playwright install chromium`);
  without it the build warns and leaves this test out. It cannot stand in
  for a Quest: the real gamepad mapping, vibration and frame timing wait for
  the headset.

All run in `colcon test` and `run_tests.sh`; none touches a robot.
