uint64 generation
uint64 sample
# Random ID for this tracker process, to detect competing command sources.
uint64 tracker_id
string mode
string[] joints
# Requested radians/s. Driver owns integration, acceleration and limits.
float64[] velocity
bool reset_velocity
bool can_yield
float64 pan_lower
float64 pan_upper
string[] limited
uint32 stable_targets
float64[] error_px
int32 search_phase
string loss_json
