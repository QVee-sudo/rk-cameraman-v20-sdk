"""Model-side search using the current RGB, optional angle and frozen first template."""
import copy
import hashlib
import os
import time

if __package__:
    from . import recovery_policy as policy
else:
    import recovery_policy as policy


def _ms(start):
    return (time.perf_counter_ns() - start) / 1e6


def _template_sha(templates):
    return [{k: hashlib.sha256(v.detach().cpu().contiguous().numpy().tobytes()).hexdigest()
             for k, v in row.items()} for row in templates[1]]


def _blank(stark, frame, selection):
    """This frame had no usable STARK observation. Reuse no prior frame or old score."""
    return dict(selectionId=selection['selectionId'], logicalSubjectId=selection['logicalSubjectId'],
                state='lost', bboxPixels=None, rawBBox=None, rawScore=None,
                publicScoreStrictlyGreater=.25, sourceFrameIndex=frame['frameIndex'],
                sourceTTLSeconds=.4, initialization=False, trackId=None, identityConfirmed=False,
                world=None, processingIndex=stark.tracker.frame_id,
                templateIntervals=list(stark.tracker.update_intervals),
                networkInputs=[], networkOutputs=[], crops=[])


def probe(model, rgb, frame, candidate, templates):
    """Isolate every STARK proposal and never call initialize or reset."""
    st = model.stark
    tr = st.tracker
    saved = tr.state, tr.frame_id, tr.z_dict1, tr.z_dict_list
    hooks = st.inputs, st.outputs, st.crops, st.prems, model.calls.ms, model.calls.context
    if st.current != frame['streamId'] or st.current not in st.initialized:
        raise RuntimeError("Search cannot initialize a new stream")
    try:
        tr.state, tr.frame_id = list(candidate['detectorBox']), 0
        tr.z_dict1, tr.z_dict_list = copy.deepcopy(templates)
        st.inputs, st.outputs, st.crops = [], [], []
        model.calls.context = dict(model.calls.context, phase='search-probe',
                                   candidateId=candidate['candidateId'])
        out, timing = st.process(rgb, frame, model.selection)
        if (tr.frame_id != 1 or out['initialization'] or len(out['crops']) != 1
                or out['crops'][0]['inputBox'] != candidate['detectorBox']):
            raise RuntimeError('Unexpected search state change')
        return out, timing
    finally:
        tr.state, tr.frame_id, tr.z_dict1, tr.z_dict_list = saved
        st.inputs, st.outputs, st.crops, st.prems, model.calls.ms, model.calls.context = hooks


class Recovery:
    def __init__(self, mode, encoder=None):
        if mode not in ('B', 'C') or (mode == 'C') != (encoder is not None):
            raise ValueError("mode and encoder disagree")
        self.mode, self.encoder = mode, encoder
        self.reset()

    def reset(self):
        self.search = policy.Search()
        self.templates = self.template_sha = self.anchor = None
        self.previous_arrival = None
        self.provisional = None

    def validate(self, request, previous):
        if previous is not None and any(request[k] != previous[k] for k in ('selectionId', 'modelRunId')):
            raise ValueError('Reacquisition cannot change the task identity')
        if type(request.get('previousAccepted')) is not bool:
            raise ValueError('Previous frame review required')
        return policy.observation(request, self.mode)

    def _review_previous(self, tracker, ns, accepted, meta):
        """Only the ROS consumer can check arrival freshness and reset barriers.

        Requests are serial and bound to one frame sequence. A rejected proposal
        cannot seed either the consecutive-pair decision or a new STARK track.
        Rejecting a provisional recovery does not renew the search time budget.
        """
        search = self.search
        if self.provisional is not None:
            box, index, lost_at = self.provisional
            self.provisional = None
            if accepted:
                tracker.state, tracker.frame_id = box, index
                tracker.z_dict1, tracker.z_dict_list = copy.deepcopy(self.templates)
            else:
                search.start = lost_at
            meta['previousRecoveryCommitted'] = accepted
        if not accepted:
            search.previous = None
            if search.start is None:
                # Never propagate an ordinary stale STARK tracking update.
                search.begin(ns, 'previous-rejected')
                tracker.z_dict1, tracker.z_dict_list = copy.deepcopy(self.templates)
                meta['trigger'] = search.cause
            meta['previousRejected'] = True

    def step(self, model, rgb, request, observation, detection, started, before, detector_ms):
        ns, hint, hint_state = observation
        lockstep = os.environ.get("RK_FOLLOW_LOCKSTEP") == "1"
        if lockstep and (os.environ.get("RK_FOLLOW_LOCKSTEP_SESSION") != request["frame"]["runId"]
                         or os.environ.get("RK_FOLLOW_FLOW_MODE") != "fix"):
            raise ValueError("candidate evidence from a different simulation")
        evidence_time = ns if lockstep else started
        frame = request['frame']
        idx = frame['frameIndex']
        st, search = model.stark, self.search
        tr = st.tracker
        timing = dict(tracking=0., detector=detector_ms, probes=0., reid=0.)
        meta = dict(mode=self.mode, phase='tracking', attempt=search.attempt, reason='tracked',
                    trigger=None, reacquired=False, cue=request['recovery'], hintStatus=hint_state,
                    bearingRad=hint['bearingRad'] if hint else None, hintUsed=False,
                    candidates=[], timingMs=timing, detectorRan=detection is not None)
        original = model.calls.context
        if idx:
            self._review_previous(tr, ns, request['previousAccepted'], meta)
        context = dict(original, mode=self.mode, attempt=search.attempt)
        totals = dict(preprocessMs=0., inferenceMs=0., postprocessMs=0.)

        def accumulate(values):
            for name in totals:
                totals[name] += values[name]

        def encode(box, name):
            model.calls.context = dict(context, phase='reid', candidateId=name)
            begin = time.perf_counter_ns()
            vector, evidence = self.encoder.encode(rgb, box)
            timing['reid'] += _ms(begin)
            totals['inferenceMs'] += evidence['forwardMs']
            totals['preprocessMs'] += evidence['preprocessMs']
            return vector, evidence

        def finish(out):
            meta.update(attempt=search.attempt, templateSHA256=self.template_sha,
                        networkCalls={k: n-before.get(k, 0) for k, n in model.calls.counts.items()
                                      if n != before.get(k, 0)})
            if self.encoder is not None:
                meta['appearanceThreshold'] = policy.THETA
            model.calls.context = original
            self.previous_arrival = evidence_time
            timing['total'] = _ms(started)
            return dict(out, recovery=meta), totals, detection

        if search.start is None:
            saved_box, saved_index = tr.state, tr.frame_id
            model.calls.context = dict(context, phase='initial-template' if idx == 0 else 'track')
            begin = time.perf_counter_ns()
            tracked, costs = st.process(rgb, frame, model.selection)
            timing['tracking'] = _ms(begin)
            accumulate(costs)
            if idx == 0:
                if not tracked['initialization']:
                    raise RuntimeError("Missing common STARK template")
                self.templates = copy.deepcopy((tr.z_dict1, tr.z_dict_list))
                self.template_sha = _template_sha(self.templates)
                meta['reason'] = 'initial-selection'
                if self.encoder is not None:
                    self.anchor, meta['initialAppearance'] = encode(model.selection['initBoxPixels'], 'initial')
                return finish(tracked)

            force = request['recovery']['forceLost']
            cause = policy.trigger(tracked, hint, force)
            meta['hintUsed'] = bool(hint and hint['source'] == 'sim' and tracked['state'] == 'tracked'
                                    and tracked['rawScore'] >= policy.MIN_SCORE and not force)
            if not cause:
                return finish(tracked)
            # Keep the discarded result as evidence, never as a public valid box.
            meta.update(trigger=cause, suspect=dict(state=tracked['state'], rawBBox=tracked['rawBBox'],
                        rawScore=tracked['rawScore'], processingIndex=tracked['processingIndex']))
            tr.state, tr.frame_id = saved_box, saved_index
            tr.z_dict1, tr.z_dict_list = copy.deepcopy(self.templates)
            search.begin(ns, cause)
            context.update(attempt=search.attempt)

        missing = _blank(st, frame, model.selection)
        action = search.admit(ns)
        meta.update(phase='search', cause=search.cause, searchStep=search.scans,
                    lostAtNs=search.start, elapsedNs=ns-search.start)
        if action != 'scan':
            meta.update(phase='timeout' if action == 'timeout' else 'search', reason=action)
            return finish(missing)

        model.calls.context = dict(context, phase='search-detector')
        begin = time.perf_counter_ns()
        detection, costs = model.detector.process(rgb, frame)
        timing['detector'] = _ms(begin)
        accumulate(costs)
        rows = policy.people(detection['detections'], hint)
        meta.update(detectorRan=True, candidates=rows, hintUsed=meta['hintUsed'] or bool(rows and hint))
        proposals = [r for r in rows if r['reason'] == 'probe']
        if len(proposals) > policy.MAX_PROBES:
            for row in proposals:
                row['reason'] = 'over-cap'
            search.previous = None
            meta['reason'] = 'candidate-overflow'
            return finish(missing)
        hits = {}
        for row in proposals:
            name = row['candidateId']
            model.calls.context = context
            begin = time.perf_counter_ns()
            hit, costs = probe(model, rgb, frame, row, self.templates)
            row['probeMs'] = _ms(begin)
            timing['probes'] += row['probeMs']
            accumulate(costs)
            row['crop'] = hit['crops'][0]
            row['networkInputs'] = hit['networkInputs']
            hits[name] = hit
            policy.evaluate(row, rows, hit, hint)
            if row['eligible'] and self.encoder is not None:
                vector, row['appearance'] = encode(row['detectorBox'], name)
                policy.appearance(row, self.encoder.distance(self.anchor, vector))
        if self.previous_arrival is not None and evidence_time-self.previous_arrival > 800_000_000:
            search.previous = None
            meta['previousRosExpired' if lockstep else 'previousWallExpired'] = True
        winner = search.select(rows, ns, idx, meta)
        if winner is None:
            return finish(missing)

        # The current probe supplies this reply. Commit its position only after
        # the consumer's timing and acceptance checks, before the next frame.
        accepted = hits[winner]
        if _template_sha(self.templates) != self.template_sha:
            raise RuntimeError("Frozen initial template mutated")
        self.provisional = (list(accepted['rawBBox']), accepted['processingIndex'], meta['lostAtNs'])
        return finish(accepted)
