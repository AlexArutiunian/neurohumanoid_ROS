# Coordinates in the original sensor image, before any display rotation.
std_msgs/Header header
bool valid
float32 sensor_x
float32 sensor_y
float32 confidence
uint32 image_width
uint32 image_height
# A camera/orientation failure must never be treated as a face leaving the frame.
bool sensor_fault
