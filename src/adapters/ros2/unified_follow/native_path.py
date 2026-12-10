"""Transport already-produced native forecast points to a bounded ROS path.

No prediction, target selection, filtering, extrapolation or deadline changes.
"""
import math

def native_forecast_path(reference,odometry,camera):
    positions=[reference['control']['position']]
    forecast=reference.get('forecast') or {};duration=forecast.get('duration',0.)
    if not math.isfinite(duration) or not 0<=duration<=.5:raise ValueError('FORECAST_BOUND')
    last=-1.
    samples=forecast.get('samples',[])
    if len(samples)>64:raise ValueError('FORECAST_COUNT')
    for sample in samples:
        offset=sample['offset']
        if not math.isfinite(offset) or offset<0 or offset>duration or offset<=last:raise ValueError('FORECAST_ORDER')
        last=offset
        if offset>0:positions.append(sample['position'])
    anchors=[(odometry['x'],odometry['y'])]
    for p in positions:
        if not all(math.isfinite(p[k]) for k in ('x','y','z')):raise ValueError('NONFINITE_POSITION')
        anchors.append((p['z']-(camera['z']-odometry['x']),-p['x']-(-camera['x']-odometry['y'])))
    segments=[math.dist(a,b) for a,b in zip(anchors,anchors[1:])]
    if sum(segments)>20 or sum(max(1,math.ceil(d/.08)) for d in segments)>256:raise ValueError('PATH_BOUND')
    path=[]
    for a,b,length in zip(anchors,anchors[1:],segments):
        if length<1e-12:continue
        count=max(1,math.ceil(length/.08));yaw=math.atan2(b[1]-a[1],b[0]-a[0])
        segment=[(a[0]+(b[0]-a[0])*i/count,a[1]+(b[1]-a[1])*i/count,yaw) for i in range(count+1)]
        path.extend(segment if not path else segment[1:])
    if not path:raise ValueError('EMPTY_PATH')
    if len(path)>256:raise ValueError('PATH_BOUND')
    return path
