"""Same-host model RPC and inference readiness before control timing starts."""
import json
import socket


def model_rpc(socket_path, request, *, timeout=20):
    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as connection:
        connection.settimeout(timeout)
        connection.connect(str(socket_path))
        connection.sendall((json.dumps(request, allow_nan=False) + '\n').encode())
        with connection.makefile('rb') as incoming:
            raw = incoming.readline(1024 * 1024)
        if not raw.endswith(b'\n'):
            raise RuntimeError('Model response missing or oversized')
        reply = json.loads(raw)
        if reply.get('op') == 'error':
            raise RuntimeError(reply.get('error', 'Model request rejected'))
        return reply


def require_backend(reply, expected, *, operation=None):
    """Only the original native provider may omit its backend identifier."""
    if not isinstance(reply, dict) or (operation and reply.get('op') != operation):
        raise RuntimeError('INVALID_MODEL_REPLY')
    actual = reply.get('ranging_backend', 'native_depth')
    if expected not in ('native_depth', 'height_prior', 'learned_depth') or actual != expected:
        raise RuntimeError(f'MODEL_RANGING_BACKEND_MISMATCH: expected {expected!r}, got {actual!r}')
    if actual != 'learned_depth' and reply.get('learnedDepth') is not None:
        raise RuntimeError('UNEXPECTED_LEARNED_DEPTH')


def require_ready(reply, *, budget_ms=800, ranging_backend='native_depth', operation=None):
    require_backend(reply, ranging_backend, operation=operation)
    report = reply.get('readiness') or {}
    if not (report.get('inferenceReady') is True and
            report.get('trackingStateReset') is True and
            type(report.get('checkCycleMs')) in (int, float) and
            0 <= report['checkCycleMs'] <= budget_ms):
        raise RuntimeError('INFERENCE_NOT_READY: model loading alone does not authorize control')
    return report


def prepare_inference(socket_path, frame, *, budget_ms=800, ranging_backend='native_depth'):
    # Check the running provider before consuming its one-shot warmup.
    status = model_rpc(socket_path, dict(op='status'), timeout=5)
    require_backend(status, ranging_backend, operation='status')
    reply = model_rpc(socket_path, dict(op='warmup', frame=frame, budgetMs=budget_ms), timeout=90)
    return require_ready(reply, budget_ms=budget_ms, ranging_backend=ranging_backend, operation='warmup')
