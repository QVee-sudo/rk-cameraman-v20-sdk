"""Only RGB tracking boxes, calibration and robot pose enter this causal track."""
from collections import deque
from dataclasses import dataclass
import math
from statistics import median

NS = 1_000_000_000
HEIGHT_M = 1.70                 # generic standing-person prior, no per-run fit
WIDTH, HEIGHT = 320, 240
MAX_WALK = 2.0
FIT_NS = 900_000_000
GAP_NS = 500_000_000
PAIR_NS = 200_000_000
MIN_HEIGHT_PX = 16
MIN_POINTS = 3


@dataclass(frozen=True)
class Frame:
    stamp: int
    camera: tuple
    optical_yaw: float
    pitch: float
    fx: float
    cx: float
    searching: bool
    fresh: bool
    box: tuple | None
    fy: float | None = None
    cy: float | None = None
    width: int = WIDTH
    height: int = HEIGHT


def _finite(values):
    return all(type(x) in (float, int) and math.isfinite(x) for x in values)


def _metadata_ok(f):
    return (type(f.stamp) is int and f.stamp >= 0 and
            type(f.fresh) is bool and type(f.searching) is bool and
            type(f.width) is int and f.width > 0 and
            type(f.height) is int and f.height > 0 and
            isinstance(f.camera, (tuple, list)) and len(f.camera) == 3 and
            _finite((*f.camera, f.optical_yaw, f.pitch, f.fx, f.cx)) and
            f.fx > 0 and 0 <= f.cx < f.width and abs(f.pitch) < math.pi/2 and
            (f.fy is None or (_finite((f.fy,)) and f.fy > 0)) and
            (f.cy is None or (_finite((f.cy,)) and 0 <= f.cy < f.height)))


def frame_from_pose(stamp_ns, bbox, matrix, pitch, k, searching, fresh,
                    width=WIDTH, height=HEIGHT):
    """Unpack the same-exposure optical-to-odom transform, with no roll model.

    Optical axes are right, down, forward. Positive yaw turns left in odom.
    Pass pitch=None to derive it from the forward axis, or the same derived
    angle when already computed by the caller.
    """
    if (matrix is None or len(matrix) != 16 or k is None or len(k) != 9
            or not _finite(matrix) or not _finite(k)):
        raise ValueError('invalid transform or K')
    horizontal = math.hypot(matrix[2], matrix[6])
    if horizontal < 1.e-8:
        raise ValueError('undefined optical yaw')
    elevation = math.atan2(matrix[10], horizontal)
    if pitch is not None and (not _finite((pitch,)) or abs(pitch-elevation) > 1.e-6):
        raise ValueError('inconsistent optical pitch')
    f = Frame(stamp_ns, (matrix[3], matrix[7], matrix[11]),
              math.atan2(matrix[6], matrix[2]), elevation, k[0], k[2],
              searching, fresh, tuple(bbox) if bbox is not None else None,
              k[4], k[5], width, height)
    if not _metadata_ok(f):
        raise ValueError('invalid RGB frame metadata')
    return f


def position(f):
    """Approximate the vertical subject axis using upper/lower box-edge rays."""
    if not _metadata_ok(f):
        return None, 'invalid-rgb-metadata'
    if not f.fresh:
        return None, 'old-reply'
    if f.box is None:
        return None, 'no-rgb-box'
    if not isinstance(f.box, (tuple, list)) or len(f.box) != 4 or not _finite(f.box):
        return None, 'invalid-rgb-box'
    x,y,w,h = f.box
    if not (0<x<x+w<f.width and 0<y<y+h<f.height and h>=MIN_HEIGHT_PX):
        return None, 'clipped-or-small'
    # P84 fallback only. P85 uses the measured intrinsics on both axes.
    fy = f.fx if f.fy is None else f.fy
    cy = (f.height-1)/2 if f.cy is None else f.cy
    sn,cs = math.sin(f.pitch),math.cos(f.pitch)
    top,bottom = (cy-y)/fy,(cy-y-h)/fy
    ftop,fbottom = cs-sn*top,cs-sn*bottom
    if min(ftop,fbottom)<=0:
        return None,'undefined-ray'
    diff = (sn+cs*top)/ftop - (sn+cs*bottom)/fbottom
    if diff <= 1.e-8:
        return None,'undefined-height'
    forward = HEIGHT_M / diff
    right = ((x+w/2-f.cx)/f.fx) * forward / ((ftop+fbottom)/2)
    c,s = math.cos(f.optical_yaw),math.sin(f.optical_yaw)
    xy = (f.camera[0]+c*forward+s*right, f.camera[1]+s*forward-c*right)
    return (xy, 'measured') if _finite(xy) else (None, 'undefined-ray')


def fit(rows):
    """Median pair slopes and median extrapolated positions, evaluated at the last tick."""
    if len(rows)<MIN_POINTS or rows[-1][0]-rows[0][0]<PAIR_NS:
        return None
    pairs=[(a,b,(b[0]-a[0])/NS) for i,a in enumerate(rows)
           for b in rows[i+1:] if b[0]-a[0]>=PAIR_NS]
    velocity=[median((b[k]-a[k])/dt for a,b,dt in pairs) for k in (1,2)]
    factor=min(1.,MAX_WALK/max(1.e-12, math.hypot(*velocity)))
    vx,vy = (v*factor for v in velocity)
    stamp = rows[-1][0]
    xy=[median(p[k]+(stamp-p[0])/NS*v for p in rows) for k,v in ((1,vx),(2,vy))]
    return stamp,*xy,vx,vy


class Track:
    def __init__(self):
        self.clear()

    def clear(self):
        """Start a new session. The caller also resets the phone alignment."""
        self._last_stamp = None
        self._searching = False
        self.samples=deque()
        self.last=None

    def ingest(self, frame):
        # Only pre-search replies are eligible. Even a successful return's current
        # box cannot revise the direction issued for that exposure.
        if not _metadata_ok(frame):
            return None, 'invalid-rgb-metadata'
        if self._last_stamp is not None and frame.stamp <= self._last_stamp:
            return None, 'non-increasing-stamp'
        self._last_stamp = frame.stamp
        if frame.searching:
            self._searching = True
            return None,'query'
        if self._searching:
            self.samples.clear()
            self.last = None
            self._searching = False
        xy,why=position(frame)
        if xy is None:
            return None,why
        t=frame.stamp
        if self.samples and t-self.samples[-1][0]>GAP_NS:
            self.samples.clear()
            self.last=None
        if self.last:
            s,x,y,vx,vy=self.last
            dt=(t-s)/NS
            if math.hypot(xy[0]-x-vx*dt,xy[1]-y-vy*dt)>.65+2.5*dt:
                return None,'rgb-innovation'
        while self.samples and self.samples[0][0]<t-FIT_NS:
            self.samples.popleft()
        self.samples.append((t,*xy))
        self.last=fit(list(self.samples))
        return self.last,'anchor' if self.last else 'priming'
