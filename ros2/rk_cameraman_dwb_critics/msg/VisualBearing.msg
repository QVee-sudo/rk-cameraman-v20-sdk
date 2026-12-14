# 同一张图像的观测。时间戳为曝光仿真时刻，坐标系为 odom。
std_msgs/Header header
bool valid
float64 sight_yaw_rad
float64 sight_rate_rad_s
float64 gimbal_yaw_rad
float64 gimbal_limit_rad
float64 gimbal_slew_rad_s
# 扣除人物框半宽后允许的横向光轴偏角。
float64 frame_margin_rad
