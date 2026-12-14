string class_name
float32 confidence
float32 center_u_px
float32 center_v_px
float32 err_u_px
float32 err_v_px
float32 area_px
geometry_msgs/Vector3 relative_offset_body  # metres; all zero if the object's real size is not configured
float32 width_px
float32 height_px
bool has_yaw     # yaw_rad is measured (flat targets only)
float32 yaw_rad  # turn needed to face the target squarely, positive to the right
