"""ROS-step scheduling checks; no prediction or timestamp rewriting."""
from clock_policy import uses_ros_time
from fractions import Fraction

def processed_input_ros(scheme,clock_ros,state_ros,core_ros):
 # RGB goals run on completed images, not on the native planner's core tick.
 # Acknowledge its consumed clock/state separately; never claim model completion.
 return core_ros if scheme=='native_depth' else min(clock_ros,state_ros)

def native_step_ready(ros_ns,state_ros_ns,hz):
 if state_ros_ns!=ros_ns:return False
 # Nanosecond stamps are rounded; preserve the requested cadence, not callback rate.
 rate=Fraction(str(hz));scaled=ros_ns*rate.numerator;period=1_000_000_000*rate.denominator;remainder=scaled%period
 return min(remainder,period-remainder)<=rate.numerator

def result_ready(cfg,future,ros_ns):
 if future is None or not future.done():return False
 # Let the existing error path consume failed jobs; a successful future frame waits
 # for its source clock instead of being dropped or receiving a replacement stamp.
 return not uses_ros_time(cfg) or future.exception() is not None or future.result()['source_sim']<=ros_ns
