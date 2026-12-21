"""Public frame evidence only. No ROS, model, truth or motion imports."""
import math
import os

MIN_SCORE = .35                   # unchanged follow_node gate
MAX_ATTEMPT_NS = 15_000_000_000  # capture clock, independent of the 3 s servo limit
MAX_SCANS = 100
MAX_PROBES = 4
SCAN_NS = 200_000_000
MIN_NEW_NS = 50_000_000
MAX_PAIR_NS = 300_000_000
THETA = .6464670830562907         # fixed L2 distance
KEYS = {'mode', 'fx', 'cx', 'bearingRad', 'errorRad', 'stampNs', 'validUntilNs', 'source', 'forceLost'}


def configured_mode():
    """Both enabled profiles use the same direction-only worker."""
    value = os.environ.get('RK_FOLLOW_RECOVERY', 'off')
    if value not in ('off', 'visual', 'magnetic'):
        raise ValueError('RK_FOLLOW_RECOVERY must be off, visual or magnetic')
    return value


def check_profile(request, mode):
    if mode == 'off':
        if any(k in request for k in ('recovery', 'recoveryMode', 'previousAccepted')):
            raise ValueError('Recovery requested from a baseline worker')
        return
    if mode not in ('visual', 'magnetic') or request.get('recoveryMode') != mode:
        raise ValueError('Recovery profile mismatch')
    frame = request['frame']
    session = frame['runId']
    if (not isinstance(session, str) or not session or session in ('.', '..') or '/' in session or '\\' in session
            or type(request.get('previousAccepted')) is not bool
            or request.get('shotEpoch') != 1 or type(request['shotEpoch']) is not int
            or not finite(frame['capturedAtSimSeconds']) or frame['capturedAtSimSeconds'] < 0
            or frame['streamId'] != session + '/rgb' or request.get('modelRunId') != session + '/model'
            or request.get('selectionId') != session + '/person'
            or frame['imagePath'] != f"{session}/public/rgb/{frame['frameIndex']:04d}.png"):
        raise ValueError('Invalid capture or selection context')
    observation(request, 'B')


def check_reply(request, result):
    """Match observables, not just a locally incremented frame index."""
    frame = request['frame']
    for source, keys in (
        (request, ('requestId', 'shotEpoch', 'selectionId', 'modelRunId', 'recoveryMode')),
        (frame, ('runId', 'streamId', 'frameIndex', 'imageSha256', 'capturedAtSimSeconds', 'width', 'height')),
    ):
        for key in keys:
            if type(result.get(key)) is not type(source[key]) or result[key] != source[key]:
                raise ValueError('Model reply mismatch: ' + key)
    meta = result.get('recovery')
    if (not isinstance(meta, dict) or meta.get('mode') != 'B'
            or meta.get('cue') != request['recovery'] or result.get('status') != 'ok'
            or result.get('schema') != 'v1-model-result/0.1'
            or type(meta.get('hintUsed')) is not bool
            or type(result.get('sourceFrameIndex')) is not int or result['sourceFrameIndex'] != frame['frameIndex']
            or type(meta.get('attempt')) is not int or meta['attempt'] < 0):
        raise ValueError('Missing or mismatched recovery evidence')
    phase = meta.get('phase')
    box = result.get('bboxPixels')
    if (meta.get('reacquired') is not (phase == 'recovered')
            or result.get('initialization') is not (frame['frameIndex'] == 0)):
        raise ValueError('Inconsistent selection or recovery phase')
    if frame['frameIndex'] == 0:
        if phase != 'tracking' or result.get('state') != 'uninitialized' or box is not None:
            raise ValueError('Expected a fresh initialization')
    elif phase in ('search', 'pending', 'timeout'):
        if box is not None or result.get('state') != 'lost':
            raise ValueError('Unconfirmed target in recovery reply')
    elif phase in ('tracking', 'recovered'):
        if (result.get('state') != 'tracked'
                or not finite(result.get('rawScore')) or result['rawScore'] < MIN_SCORE
                or not isinstance(box, list) or len(box) != 4 or not all(map(finite, box))
                or min(box[2:]) <= 0):
            raise ValueError('Invalid tracked result')
    else:
        raise ValueError('Unknown recovery phase')


def finite(x):
    return type(x) in (int, float) and math.isfinite(x)


def observation(request, mode):
    """The stamp of the current image bounds which external hints can be used."""
    data = request.get('recovery')
    if not isinstance(data, dict) or set(data) != KEYS or data['mode'] != mode:
        raise ValueError('recovery request mode or fields')
    if (type(data['forceLost']) is not bool or not finite(data['fx']) or data['fx'] <= 0
            or not finite(data['cx']) or not 0 <= data['cx'] <= request['frame']['width']):
        raise ValueError('camera or force flag')
    ns = round(request['frame']['capturedAtSimSeconds'] * 1e9)
    stamp, limit, src = data['stampNs'], data['validUntilNs'], data['source']
    if data['bearingRad'] is None:
        return ns, None, 'missing'
    if (src not in ('history', 'sim') or not finite(data['bearingRad'])
            or abs(data['bearingRad']) > math.pi or not finite(data['errorRad'])
            or not 0 <= data['errorRad'] <= math.pi or type(stamp) is not int or type(limit) is not int):
        return ns, None, 'invalid'
    ttl = MAX_PAIR_NS if src == 'sim' else 1_000_000_000
    if stamp < 0 or not stamp <= ns < limit or limit-stamp > ttl:
        return ns, None, 'expired-or-future'
    return ns, data, 'valid'


def angle_cost(box, hint):
    if hint is None:
        return 0.
    x, _, w, _ = box
    cx, fx = hint['cx'], hint['fx']
    center = math.atan2(x + w/2 - cx, fx)
    half = (math.atan2(x+w-cx, fx) - math.atan2(x-cx, fx)) / 2
    # Camera optical +right. Error metadata is not a controllable gate multiplier.
    return abs(center - hint['bearingRad']) / (math.radians(6) + half)


def iou(a, b):
    x, y, w, h = a
    u, v, s, t = b
    area = max(0., min(x+w, u+s) - max(x, u)) * max(0., min(y+h, v+t) - max(y, v))
    return area / (w*h + s*t - area)


def trigger(output, hint, force):
    if force:
        return 'forced'
    if output['state'] != 'tracked' or output['bboxPixels'] is None:
        return 'stark-lost'
    if not finite(output['rawScore']) or output['rawScore'] < MIN_SCORE:
        return 'below-follow-score'
    # A delayed estimate of our own past track is not independent drift evidence.
    if hint and hint['source'] == 'sim' and angle_cost(output['bboxPixels'], hint) > 1:
        return 'bearing-disagreement'
    return None


def people(detections, hint):
    rows = []
    for j, d in enumerate(detections):
        if d['classId'] != 0:
            continue
        cost = angle_cost(d['bboxPixels'], hint)
        rows.append(dict(candidateId=f'yolo-{j}', detectorBox=d['bboxPixels'], detectorScore=d['score'],
                         bearingCost=cost, eligible=False, reason='outside-bearing' if cost > 1 else 'probe'))
    return rows


def evaluate(row, rows, out, hint):
    box, score = out['rawBBox'], out['rawScore']
    overlap = iou(box, row['detectorBox'])
    competing = max((iou(box, x['detectorBox']) for x in rows if x is not row), default=0.)
    row.update(rawBBox=box, score=score, detectorIoU=overlap, competingIoU=competing,
               matchedBearingCost=angle_cost(box, hint))
    if out['state'] != 'tracked' or not finite(score) or score < MIN_SCORE:
        row['reason'] = 'stark-score'
    elif overlap < .30:
        row['reason'] = 'detector-mismatch'
    elif competing >= overlap:
        row['reason'] = 'different-or-ambiguous-person'
    elif row['matchedBearingCost'] > 1:
        row['reason'] = 'regressed-outside-bearing'
    else:
        score = score - .35 * row['bearingCost']
        row.update(eligible=True, reason='eligible', baseRankScore=score, rankScore=score)


def appearance(row, distance):
    if not row['eligible'] or not finite(distance) or distance < 0:
        raise ValueError('invalid appearance input')
    row.update(appearanceDistance=distance, appearancePenalty=.35*(distance/THETA),
               appearanceEligible=distance <= THETA)
    row['rankScore'] -= row['appearancePenalty']
    if not row['appearanceEligible']:
        row.update(eligible=False, reason='outside-appearance')


class Search:
    def __init__(self):
        self.attempt = 0
        self.start = self.previous = self.last = None
        self.scans = 0
        self.cause = None

    def begin(self, ns, cause):
        self.attempt += 1
        self.start, self.cause = ns, cause
        self.last = self.previous = None
        self.scans = 0

    def admit(self, ns):
        if ns - self.start >= MAX_ATTEMPT_NS or self.scans >= MAX_SCANS:
            self.previous = None
            return 'timeout'
        if self.last is not None and ns - self.last < (MIN_NEW_NS if self.previous else SCAN_NS):
            self.previous = None
            return 'rate-limit'
        self.last = ns
        self.scans += 1
        return 'scan'

    def select(self, rows, ns, index, meta):
        previous, self.previous = self.previous, None
        valid = sorted((r for r in rows if r['eligible']), key=lambda r: -r['rankScore'])
        if not valid:
            meta.update(phase='search', reason='no-eligible' if rows else 'no-person')
            return None
        best = valid[0]
        margin = best['rankScore']-valid[1]['rankScore'] if len(valid) > 1 else None
        meta.update(candidateId=best['candidateId'], margin=margin)
        if margin is not None and margin < .05:
            meta.update(phase='search', reason='ambiguous')
            return None
        if (previous is not None and index == previous[0]+1
                and MIN_NEW_NS <= ns-previous[1] <= MAX_PAIR_NS):
            overlap = iou(previous[2], best['rawBBox'])
            detector_overlap = iou(previous[3], best['detectorBox'])
            meta.update(previousIoU=overlap, previousDetectorIoU=detector_overlap,
                        previousFrameIndex=previous[0], pairDeltaNs=ns-previous[1])
            if min(overlap, detector_overlap) >= .30:
                self.start = None
                meta.update(phase='recovered', reason='consecutive', reacquired=True)
                return best['candidateId']
        self.previous = index, ns, best['rawBBox'], best['detectorBox']
        meta.update(phase='pending', reason='need-consecutive')
        return None
