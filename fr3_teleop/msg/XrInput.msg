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

float32 trigger    # 0 to 1
bool button_a
bool button_b

# Reference-space reset events (a recentre) seen since the page started. A
# count rather than a flag, so a dropped message cannot hide one.
uint32 space_resets

# XRSession.visibilityState: visible, visible-blurred or hidden.
string visibility
