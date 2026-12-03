# One XR frame of the right controller, as the bridge received it from the
# WebXR page. One message rather than a pose and a Joy, so the pose, the
# buttons and the counters can never be paired from different frames.

# stamp: PC time the bridge received the frame. The headset's clock is not
# the PC's, so arrival is the only stamp an age can be computed from.
# frame_id: the WebXR reference space the pose is in (e.g. "xr_local").
std_msgs/Header header

# Which XR session the frame comes from: a random number the page picks for
# every new immersive session. A page reload or leaving and re-entering VR
# gives a new 'local' reference space with its own yaw, so a change means
# the calibration no longer holds.
uint32 xr_session

# The page's frame counter, from page load. A gap is a dropped frame; a
# repeat is a resend and does not refresh the heartbeat.
uint32 seq

# XRFrame time on the headset (performance.now() clock, ms). Only
# differences between frames mean anything.
float64 headset_time_ms

# The right controller's grip space in the reference space, metres.
geometry_msgs/Pose grip

# False when the headset only estimates the pose (emulatedPosition: the
# controller is out of the cameras' view) or has none.
bool tracked

# The grip button, the clutch: its analog value (0 to 1; the node applies
# hysteresis) and how many presses the page has counted, so a release and a
# press inside one gap in the stream are still seen.
float32 squeeze
uint32 squeeze_presses

# The rest of the right controller, so later features (a precision toggle,
# speed on the thumbstick, the gripper on the trigger) need no message change.
float32 trigger           # 0 to 1
bool button_a
bool button_b
bool thumbstick_click
float32 thumbstick_x      # -1 left to +1 right
float32 thumbstick_y      # -1 pushed away from you (up) to +1 pulled toward you, as WebXR reports it

# The same gamepad raw, in the WebXR 'xr-standard' order (buttons: trigger,
# squeeze, touchpad, thumbstick, A, B; axes: touchpad x, y, thumbstick x, y),
# for anything the named fields above do not cover.
float32[] button_values
bool[] button_pressed
float32[] axes

# The left controller (xr-standard axes 2, 3; buttons 4, 5): its stick
# moves the tool along its own z (y) and twists it about that z (x); with
# its grip held, x jogs the Franka Hand instead. Y starts or stops an
# EPISODE. X is carried but nothing uses it yet.
# left_present is false, and the rest zero, when the page sees no left
# controller (or an older page sends none).
bool left_present
float32 left_thumbstick_x  # -1 left to +1 right
float32 left_thumbstick_y  # -1 pushed away (up) to +1 pulled toward you
float32 left_squeeze       # its grip, 0 to 1
bool left_button_x
bool left_button_y

# Reference-space reset events (a recentre) seen since the page started. A
# count rather than a flag, so a dropped message cannot hide one.
uint32 space_resets

# XRSession.visibilityState: visible, visible-blurred or hidden.
string visibility
