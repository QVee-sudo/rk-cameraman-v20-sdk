# 裁决时的机器人时钟与同一发布者的顺序号。
builtin_interfaces/Time stamp
uint64 sequence
string source

# 安全监督器最终给出的车体速度，单位 m/s 和 rad/s。
float64 speed_m_s
float64 yaw_rate_rad_s
bool valid

# 同一权威来源置位或解除停车，激活后才使用快速停车标志。
bool safety_stop
bool rapid_stop
string reason
