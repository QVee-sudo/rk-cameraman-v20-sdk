"""仿真跟踪云台的软限位和速率上限，单位为 rad 和 rad/s。"""
import math

ANGLES = (math.radians(75), math.radians(15))
SLEW = (3., 1.)
