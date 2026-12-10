"""Read actual front-corner costmap cells; unknown remains unknown."""
import math
def front_corner_values(grid,odom):
    p=grid.info.origin.position;resolution=grid.info.resolution;values=[]
    for x,y in [(.275,.225),(.275,-.225)]:
        co,si=math.cos(odom.yaw_rad),math.sin(odom.yaw_rad)
        wx=odom.x_m+co*x-si*y;wy=odom.y_m+si*x+co*y
        col=math.floor((wx-p.x)/resolution);row=math.floor((wy-p.y)/resolution)
        values.append(int(grid.data[row*grid.info.width+col]) if 0<=col<grid.info.width and 0<=row<grid.info.height else -1)
    return values
