# TELEOP bring-up: the Quest, then the arm, position only

The steps from a headset in a box to a recorded clip, with what each one must show before the next. Part A needs only the headset and this PC. Part B moves the arm.

Every stage that can move the arm needs the operator's explicit go for that run, someone holding the enabling device, the **commission** preset, and REC running. Nothing here widens a limit.

`teleop_metrics` turns each bag into the numbers asked for below:

```
ros2 run fr3_teleop teleop_metrics <bag>                       # report.md + plots in <bag>_metrics/
ros2 run fr3_teleop teleop_metrics <bag> --state <state.csv>  # the arm and the FCI timing at 1 kHz
```

## Part A: the headset only, no arm motion

The arm can stay off, or held. Only the bridge and the page run.

No developer mode (for example, a headset on someone else's account): skip steps 1 and 2 and use the Wi-Fi route in [fr3_teleop/README.md](../fr3_teleop/README.md) (https, a private hotspot, the proximity sensor taped). With the cell launch, pass `xr_host`, `xr_tls_cert` and `xr_tls_key` to `fr3_cell`. Step 4 then opens `https://<PC address>:8080`. Expect a Wi-Fi link to show more gaps than USB; on 2026-12-02 over a phone hotspot the worst was 202 ms in 80 s, and two frames came over 250 ms late in the sim session.

1. Put the Quest in developer mode, plug in the USB cable, and accept "Allow USB debugging" inside the headset. `adb devices` lists it as `device`.
2. Run `ros2 run fr3_teleop quest_usb.sh --awake`. Expect both port maps listed and "proximity sensor overridden".
3. Run `ros2 run fr3_teleop xr_bridge` (or the cell launch, which starts it). Expect `ready: page http://localhost:8080`.
4. Open `http://localhost:8080` in the Quest Browser. The page must say **Ready** (green). "Open this page from localhost" means a port map is missing.
5. Start a bag of the headset topics, in a second terminal:

   ```
   ros2 bag record -o ~/teleop_A_$(date +%Y%m%d_%H%M) /teleop_bridge/xr_input \
     /teleop_bridge/link /teleop_node/feedback /teleop_node/status /teleop_node/target_raw
   ```

6. Enter VR. Put the headset on its stand with the right controller lying still in its view.
7. **Link and tracking noise (M1), 10 minutes on the stand.** Leave everything untouched. Then pick the controller up and hold it as still as you can for 15 s, then put it back. Stop the bag (Ctrl-C).
8. **Does the session survive on the stand?** During the same 10 minutes, watch `visibility` and `tracked` in `ros2 topic echo /teleop_bridge/xr_input`. If the session pauses when the headset is put down, `--awake` did not work on this firmware: cover the proximity sensor instead (see `quest_usb.sh`). Count `tracked: false` blips while the controller is still and in view. The node treats each blip as a fault, so frequent blips would need a debounce.
9. **Grip mapping.** Squeezing the grip moves `squeeze` from 0 to 1 and back. The trigger, A, B and the stick each show in their own fields. The page counts presses with the node's 0.6 / 0.3 hysteresis. Turning the controller changes `grip.orientation` smoothly, with no sudden flips while it is held still.
10. **Vibration.** With teleop_node not running, run `ros2 topic pub --once /teleop_node/feedback fr3_teleop/msg/TeleopFeedback "{event: N}"` for N = 1 to 16 (11 to 16 are the rotation lock and the gripper's results). Note which patterns cannot be told apart by feel. The page tries `hapticActuators[0].pulse` first, then `vibrationActuator`; if neither exists it shows "no vibration".
11. Run `teleop_metrics` on the bag.

**Pass** when all of these hold:
- the page is Ready and streaming;
- the rate is near 72 frames/s;
- no gap exceeds the 250 ms input timeout;
- the session stays visible on the stand;
- every button maps;
- the vibration can be felt.

**Write these in the build log:**
- **Link:** rate, the time between frames at p50, p95 and max, the round trip at p50 and its worst p95, and the lost and rejected frame counts.
- **The worst gap's cause:** the report shows the headset's own frame times across it. Nearly the same gap there means the headset paused; a much shorter one means the link held frames back.
- **Tracking noise:**
  - Both stretches, on the stand and held, with their noise RMS and drift.
  - **The filter decision:** at commission gains, friction already lets the arm sit up to ~22 mm off its target. Noise of a millimetre or two cannot show at the arm, so no smoothing filter. Only noise approaching 10 mm, or a buzz on the arm in Part B, would be a case for a One Euro filter.

## Part B: on the arm (M5)

**Before the first run:**
- Bring the panel up on the real cell and put the arm in HOLD.
- Apply the **commission** preset. START refuses anything softer, because friction would leave the arm over 30 mm behind the hand.
- Set the drawer's TELEOP box small around the start pose, for example ±0.10 m in x and y, with z from 0.15 m above the floor to 0.15 m above the start.
- Allow TELEOP and turn REC on. REC bags everything `teleop_metrics` reads.
- For the 1 kHz arm data and the FCI timing, also run `ros2 run fr3_tracking state_recorder` in its own terminal.

| Stage | Do | Pass | Abort if |
|---|---|---|---|
| B0 friction (optional; SETPOINT, not teleop) | At commission, SETPOINT +20 mm along base x, then y, then z, and back | The settled shortfall per axis is about F/k: expect ~22 mm in x and y at 300 N/m, ~8 mm in z. If it differs a lot, set `teleop_friction_n` to the measured breakaway | anything unexpected |
| B1 calibrate | TELEOP, then the two drags (+X, then left and up) | The arm does not move. The status shows a yaw matching where the headset faces. Two, one and three ticks are felt | any equilibrium change after the START seed |
| B2 directions | Engage, move the hand 2 cm slowly along the robot's +X, and release. Then +Y, then +Z | The arm moves ~1 cm the same way each time and holds on release | any axis wrong: STOP NOW and end the session |
| B3 clutch | Release mid-move, then re-grab with the hand elsewhere | It holds where it is, with no jump on re-grab | a jump |
| B3b fast hand | Engaged, sweep the hand fast (well over 0.2 m/s), then stop | Judge by feel: the arm catches up for up to ~2 s. Accept it, or fold the lead cut into the anchor (lab to-do) | anything unexpected |
| B4 faults | Slow moves, one fault each: exit VR (frames stop), hide the controller, drive into a box wall then back off, STOP NOW | Each one holds. Backing off the wall moves at once. STOP NOW ends TELEOP and restores the gains | a fault that does not hold |
| B5 clip | A simple task, for example touching three taped points, position only | Smooth, no buzz, no faults | buzz or ringing |

**After each stage, run `teleop_metrics` on the REC bag**, adding `--state` with the state CSV when it was running.

**Write these in the build log:**
- **B4, the stopping distances:** the events table gives each fault's travel until the arm stopped. For a stale-input fault, the last column gives the travel since the last headset frame. That is the coast the 250 ms timeout allows; the smoke test's fake arm, which has no spring lag or overshoot, gives about 25 mm.
- **B5, the clip's numbers:**
  - the hand-to-arm delay (half the round trip, plus the target-to-arm delay);
  - how far the equilibrium led the arm;
  - how often the limits cut.
- **Controller timing** (lab to-do), from `--state`:
  - the control_command_success_rate (its minimum, and the share under 1.00);
  - the state rows more than 1.5 ms apart in robot time.

  Run this once with the cell viewer open and once without. With no session to judge, `teleop_metrics --state state_*.csv` alone reports just these.

## Part C: orientation and the gripper (M6), after Part B passes

The same rules: the operator's go for every run, someone on the enabling device, commission gains, REC on. START also refuses a wrist too soft for its friction.

| Stage | Do | Pass | Abort if |
|---|---|---|---|
| M6a | Rotation on, with `teleop_max_lead_rad` 0.10 and the box at 20 deg tilt / 45 deg twist. Turn the hand slowly about the vertical only | The tool turns the same way about the vertical, and holds on release | a turn the wrong way |
| M6b | The full rotation, then into each limit and back | Tilt and twist follow the hand. At a limit the tool stops, and turning back moves it at once. A locks and unlocks without a jump | a jump, or a wrist that keeps turning after a hold |
| M6c | The gripper on a soft object, then the cube | The trigger closes and opens it. Closing on nothing vibrates differently from closing on the part. STOP NOW never opens it. START opens it only when its width is unknown | the Hand opening by itself at any other time |
| M6d | A full pick and place: the clip for M7 | Smooth, no buzz, no faults | buzz or ringing |

After each stage, run `teleop_metrics` on the REC bag. `rot_lead_deg` and `rotation` on `/teleop_node/status` show the wrist's lead and the lock.

## After

Tuning happens on the arm. The knobs are `teleop_scale`, the slew (`teleop_setpoint_slew_mps`) and the lead cap, never the controller's limits.
