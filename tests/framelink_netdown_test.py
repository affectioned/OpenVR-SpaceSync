"""The Steam Frame service survives the network being down (issue #18).

At boot the service can start before Wi-Fi is up: sendto() raises
ENETUNREACH. It used to crash on that and stay dead. Here the first sends
fail, then the network "comes back": run() must keep going and deliver.
"""
import errno
import importlib.util
import socket
import threading
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
SERVICE = ROOT / "contrib" / "steamframe" / "service" / "spacesync-framelink.py"

spec = importlib.util.spec_from_file_location("framelink_service", SERVICE)
svc = importlib.util.module_from_spec(spec)
spec.loader.exec_module(svc)


class FlakySocket:
    """A UDP socket whose first `fail` sends raise ENETUNREACH."""

    def __init__(self, fail):
        self.fail = fail
        self.sent = []

    def sendto(self, data, addr):
        if self.fail > 0:
            self.fail -= 1
            raise OSError(errno.ENETUNREACH, "Network is unreachable")
        self.sent.append(data)
        return len(data)

    def close(self):
        pass


def main():
    flaky = FlakySocket(fail=3)
    real_socket = socket.socket
    svc.socket.socket = lambda *a, **k: flaky
    # No signal handlers in a test; run() is stopped from its own sleep
    # once two packets got through (or after 10 s), and time runs 100x
    # fast so the 1 s hello heartbeat comes around quickly.
    real_signal = svc.signal.signal
    svc.signal.signal = lambda *a, **k: None
    stop = threading.Event()

    def stopper():
        deadline = time.time() + 10
        while time.time() < deadline and len(flaky.sent) < 2:
            time.sleep(0.05)
        stop.set()

    threading.Thread(target=stopper, daemon=True).start()
    real_sleep = svc.time.sleep

    def sleep(s):
        if stop.is_set():
            raise SystemExit
        real_sleep(min(s, 0.01))

    svc.time.sleep = sleep
    real_mono = svc.time.monotonic
    t0 = real_mono()
    svc.time.monotonic = lambda: t0 + (real_mono() - t0) * 100.0
    try:
        svc.run("127.0.0.1", 29485, 30.0, ["stub"], "test", True, 5.0, use_slam_log=False)
    except SystemExit:
        pass
    finally:
        svc.socket.socket = real_socket
        svc.signal.signal = real_signal
        svc.time.sleep = real_sleep
        svc.time.monotonic = real_mono

    assert flaky.fail == 0, "the failing sends weren't attempted"
    assert len(flaky.sent) >= 2, f"nothing delivered after the network came back ({len(flaky.sent)})"
    print("ok: survived", 3, "unreachable sends, then delivered", len(flaky.sent))


if __name__ == "__main__":
    main()
