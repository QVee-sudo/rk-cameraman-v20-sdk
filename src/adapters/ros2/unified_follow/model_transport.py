"""Bounded process communication; independent of ROS observation validity."""
import json
import socket


def request_model(address, row, timeout_s=20.):
    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as connection:
        connection.settimeout(timeout_s)
        connection.connect(address)
        connection.sendall((json.dumps(row)+'\n').encode())
        with connection.makefile('rb') as incoming:
            raw=incoming.readline(1024*1024)
        if not raw or not raw.endswith(b'\n'):
            raise RuntimeError('MODEL_EOF_OR_OVERSIZED_REPLY')
        return json.loads(raw)
