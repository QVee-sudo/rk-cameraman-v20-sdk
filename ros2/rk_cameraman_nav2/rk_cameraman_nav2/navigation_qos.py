"""Pointcloud reliability is an explicit producer/consumer choice."""
def pointcloud_qos(reliable=False):
 if type(reliable) is not bool:raise ValueError('Pointcloud reliability must be boolean')
 from rclpy.qos import QoSProfile,ReliabilityPolicy,qos_profile_sensor_data
 return QoSProfile(depth=4,reliability=ReliabilityPolicy.RELIABLE) if reliable else qos_profile_sensor_data
