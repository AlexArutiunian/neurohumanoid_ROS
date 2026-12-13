# Opaque driver generation and sample. Echo both in the reply.
uint64 generation
uint64 sample
string mode
# Encoder ticks, ordered shoulder_pan, shoulder_lift, elbow_flex, wrist_flex, wrist_roll.
float64[5] positions
float64[5] encoder_zero
float64[15] origin_rpy
float64[3] optical_axis
float64[3] sensor_up
# These arrays and the reply velocity follow joints order.
string[] joints
float64[] goal
float64[] lower
float64[] upper
float64[] blocked
float64 pan_velocity
float64 speed
float64 gain
float64 min_confidence
float64 target_timeout
float64 prediction_timeout
float64 center_tolerance_px
float64 resume_tolerance_px
float64 search_span_deg
float64 search_timeout
