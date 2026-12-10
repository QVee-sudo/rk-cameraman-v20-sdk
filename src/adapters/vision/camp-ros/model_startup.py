"""Explicit, counted model startup checks. No observation or motion is published."""
import math
import time

WARMUP_ROUNDS = 2
WARMUP_DETECTOR_IMAGES = 2
WARMUP_TRACKER_IMAGES = 4
WARMUP_FORWARDS = 8


def reset_tracker(stark):
    """Use the same reset boundary as the existing provider reset operation."""
    stark.initialized.clear()
    stark.failed.clear()
    stark.current = None
    tracker = stark.tracker
    tracker.z_dict1 = {}
    tracker.z_dict_list = []
    tracker.state = None
    tracker.frame_id = 0


def warm_models(yolo, stark, rgb, frame, calls, *, budget_ms=800., clock=time.perf_counter_ns,
                before_detector=lambda: None, before_tracker=lambda: None):
    if not math.isfinite(budget_ms) or not 0 < budget_ms <= 800:
        raise ValueError('Startup check must fit the existing observation budget')
    if rgb.shape[:2] != (frame['height'], frame['width']) or min(rgb.shape[:2]) < 4:
        raise ValueError('Warmup image dimensions do not match its public frame')
    before = dict(calls.counts)
    rounds = []
    started = clock()
    width, height = frame['width'], frame['height']
    # This fixed crop exercises the template/search kernels only. It is never
    # represented as a detected person or exposed to the control application.
    crop = [width / 4, height / 4, width / 2, height / 2]
    try:
        for index in range(WARMUP_ROUNDS):
            reset_tracker(stark)
            stream = f"startup-only/{frame['runId']}/{index}"
            row = dict(frame, streamId=stream, frameIndex=0)
            selection = dict(selectionId=stream, logicalSubjectId='startup-only',
                             streamId=stream, frameIndex=0, initBoxPixels=crop)
            calls.context = dict(phase='startup-warmup', round=index,
                                 runId=frame['runId'], frameIndex=0,
                                 requestId=stream, imageSha256=frame['imageSha256'])
            begin = clock()
            before_detector()
            yolo.process(rgb, row)
            before_tracker()
            stark.process(rgb, row, selection)
            calls.context = dict(calls.context, frameIndex=1)
            before_tracker()
            stark.process(rgb, dict(row, frameIndex=1), selection)
            rounds.append(dict(index=index, elapsedMs=(clock() - begin) / 1e6))
    finally:
        reset_tracker(stark)
        calls.context = {}
    charged = {k: n - before.get(k, 0) for k, n in calls.counts.items()}
    if sum(charged.values()) != WARMUP_FORWARDS:
        raise RuntimeError('Unexpected startup forward count; readiness not granted')
    ready = rounds[-1]['elapsedMs'] <= budget_ms
    return dict(state='INFERENCE_READY' if ready else 'INFERENCE_NOT_READY',
                inferenceReady=ready, trackingStateReset=True,
                totalMs=(clock() - started) / 1e6, checkCycleMs=rounds[-1]['elapsedMs'],
                budgetMs=budget_ms, rounds=rounds, forwardCounts=charged,
                nnForwards=sum(charged.values()), decodedImages=1,
                inputShape=[height, width, 3], imageSHA256=frame['imageSha256'],
                controlObservations=0, implicitWarmups=0)
