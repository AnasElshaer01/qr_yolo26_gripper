"""Tagged, timestamped terminal output, e.g.  12:03:04.512 [DETECT] ..."""
import sys
import time

_COLORS = {
    "DETECT": "36", "OBSTACLE": "33", "STATE": "35", "ACTION": "32;1",
    "TX": "34", "RX": "90", "IK": "32", "SENSORS": "90", "WARN": "31", "ERROR": "31;1",
}
_USE_COLOR = sys.stdout.isatty()
_last = {}


def log(tag, message, throttle_key=None, every_s=0.0):
    """Print one line. With throttle_key, identical keys print at most once per every_s."""
    now = time.monotonic()
    if throttle_key is not None:
        if now - _last.get(throttle_key, -1e9) < every_s:
            return
        _last[throttle_key] = now
    stamp = time.strftime("%H:%M:%S") + f".{int((time.time() % 1) * 1000):03d}"
    label = f"[{tag}]"
    if _USE_COLOR and tag in _COLORS:
        label = f"\033[{_COLORS[tag]}m{label}\033[0m"
    print(f"{stamp} {label} {message}", flush=True)
