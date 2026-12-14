import socket
import threading
import time

from auv_vision import inference_server
from auv_vision.inference_client import InferenceClient

import numpy as np


def test_silent_client_does_not_block_the_next_one(monkeypatch):
    monkeypatch.setattr(inference_server, 'CLIENT_TIMEOUT_S', 0.3)
    with socket.socket() as probe:
        probe.bind(('127.0.0.1', 0))
        port = probe.getsockname()[1]
    server = inference_server.InferenceServer('', mock=True)
    threading.Thread(
        target=server.serve_forever, args=('127.0.0.1', port), daemon=True
    ).start()

    for _ in range(50):
        try:
            silent = socket.create_connection(('127.0.0.1', port))
            break
        except ConnectionRefusedError:
            time.sleep(0.05)
    with silent:
        client = InferenceClient('127.0.0.1', port, timeout=2.0)
        assert client.detect(np.zeros((48, 64, 3), np.uint8)) == []
