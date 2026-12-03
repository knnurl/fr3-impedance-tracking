# fr3_teleop

Quest 2 teleoperation on the [impedance controller](../fr3_mating_controllers/):
the right controller's motion drives the controller's equilibrium, through a
clutch, so the arm follows the hand while the grip is held. Work in progress:
position only; orientation and the gripper come later. Not yet run on a
Quest.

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
  page, which plays them on the controller.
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
  commission passes).
- **Calibration first.** Drag the controller about 20 cm along the robot's
  +X, then about 20 cm to its left and up. The first drag finds the headset's
  yaw; the second checks it, and catches a mirrored axis.
- **Clutch.** While the grip is held, the target is the last pose sent plus
  the hand's motion since the press, scaled by `teleop_scale`.
- **Holds by itself** on stale, late, resent or hidden input, a tracking
  jump, a lost controller, a recentre or a new XR session (both mean
  calibrate again), a stale robot state, or a joint near its stop. A hold
  publishes where the arm is, in the orientation START set: position-only
  teleop never changes the wrist. After a fault, release the grip before
  squeezing again.
- **Clamps** the target into the workspace box and above the floor, then to
  60 mm ahead of the arm, so the lead bound holds wherever the arm is. What
  the box cuts off is dropped from the mapping: backing the hand off a wall
  moves the arm at once. What the lead cap cuts is kept, so the arm catches
  up with a fast hand.
- **Stops by itself** and restores the gains on buzz, when the controller
  leaves ACTIVE, and on shutdown. If TRACK or a grip sequence starts during
  a session (from the command line; the panel prevents it), it stops at
  once, publishing nothing and leaving the gains to that node.
- **`~/feedback`** carries each event for the operator's hand, and
  **`~/status`** carries the state for the panel.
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
