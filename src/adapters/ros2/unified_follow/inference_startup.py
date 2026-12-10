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


def require_ready(reply, *, budget_ms=800):
    report = reply.get('readiness') or {}
    if not (report.get('inferenceReady') is True and
            report.get('trackingStateReset') is True and
            type(report.get('checkCycleMs')) in (int, float) and
            0 <= report['checkCycleMs'] <= budget_ms):
        raise RuntimeError('INFERENCE_NOT_READY: model loading alone does not authorize control')
    return report


def prepare_inference(socket_path, frame, *, budget_ms=800):
    reply = model_rpc(socket_path, dict(op='warmup', frame=frame, budgetMs=budget_ms), timeout=90)
    return require_ready(reply, budget_ms=budget_ms)
