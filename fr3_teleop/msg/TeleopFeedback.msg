# One teleop event for the operator's hand. teleop_node publishes it on
# ~/feedback; the bridge forwards it to the page, which plays a haptic
# pattern on the controller. The operator watches the arm, not the panel, so
# this is how they learn that a drag was accepted or the clutch dropped.
# Faults and clamps are sent when they begin (a clamp also when it ends),
# never once per tick.

uint8 STARTED=1         # TELEOP started: calibrate along the robot's +X
uint8 DRAG_ACCEPTED=2   # the +X drag was accepted: now left and up
uint8 CALIBRATED=3      # the second drag was accepted: squeeze to drive
uint8 DRAG_REJECTED=4   # a calibration drag was rejected (reason says why)
uint8 ENGAGED=5         # the clutch engaged: the arm follows the hand
uint8 RELEASED=6        # the clutch released: the arm holds
uint8 FAULT=7           # a fault held the arm or dropped the clutch (reason says why)
uint8 CLAMP_ON=8        # the target is cut at the lead cap, the box or the floor
uint8 CLAMP_OFF=9       # no longer cut
uint8 STOPPED=10        # TELEOP ended
uint8 ROTATION_LOCKED=11    # A: the tool keeps its orientation; the hand only moves it
uint8 ROTATION_UNLOCKED=12  # A again: the tool turns with the hand
uint8 GRIPPER_CLOSED=13     # the Hand closed on something
uint8 GRIPPER_EMPTY=14      # the Hand closed on nothing (under 3 mm)
uint8 GRIPPER_OPENED=15     # the Hand opened
uint8 GRIPPER_FAILED=16     # a Hand action failed (reason says why)
uint8 SPEED_CHANGED=17      # the stick changed the arm's top speed (reason gives it)
uint8 SPEED_LIMIT=18        # the stick asked past the fastest or the slowest speed
uint8 FINE_ON=19            # B: fine mode, the hand moves the arm a quarter as far
uint8 FINE_OFF=20           # B again: the normal scale
uint8 EPISODE_STARTED=21    # Y: the panel started an EPISODE recording (sent by the panel)
uint8 EPISODE_STOPPED=22    # Y again: the panel closed the Hand and stopped it
uint8 EPISODE_REFUSED=23    # the panel could not start or stop it (reason says why)
uint8 TRANSLATION_LOCKED=24   # A held: the hand only turns the tool, about the pivot
uint8 TRANSLATION_UNLOCKED=25 # A let go: the hand moves it again

std_msgs/Header header
uint8 event
string reason
