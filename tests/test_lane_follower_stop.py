"""Stop must be authoritative: an in-flight image callback cannot publish motion after stop.
Runs offline with stubbed ROS/Duckietown/cv modules."""
import sys, types, threading, importlib.util
from pathlib import Path
from unittest.mock import MagicMock

class _Msg:
    def __init__(self, *a, **k):
        self.header = types.SimpleNamespace(stamp=0); self.v = 0.0; self.omega = 0.0

def _load():
    for name in ("rospy", "cv2", "yaml", "duckietown", "duckietown.dtros",
                 "sensor_msgs", "sensor_msgs.msg", "duckietown_msgs",
                 "duckietown_msgs.msg", "std_msgs", "std_msgs.msg"):
        sys.modules[name] = MagicMock()
    class DTROS:
        def __init__(self, *a, **k): self.switch = True
        def log(self, *a): pass
        def on_shutdown(self): pass
    sys.modules["duckietown.dtros"].DTROS = DTROS
    sys.modules["duckietown_msgs.msg"].Twist2DStamped = _Msg
    sys.modules["sensor_msgs.msg"].CompressedImage = _Msg
    import numpy  # real numpy needed for module-level kernel
    root = Path(__file__).resolve().parents[1]
    spec = importlib.util.spec_from_file_location(
        "lane_follower_node", root / "packages/lane_follower_backup/src/lane_follower_node.py")
    m = importlib.util.module_from_spec(spec); spec.loader.exec_module(m)
    return m

def _node(m):
    n = m.LaneFollowerNode.__new__(m.LaneFollowerNode)
    n._active_lock = threading.Lock(); n._lane_active = True
    n.pub_cmd = MagicMock(); n.sub_image = MagicMock(); n.sub_enable = MagicMock()
    return n

def test():
    m = _load(); n = _node(m)
    sent = []
    n.pub_cmd.publish.side_effect = lambda msg: sent.append((msg.v, msg.omega))

    n.publish_cmd(0.15, 0.5)
    assert sent == [(0.15, 0.5)]

    # In-flight callback: computed a command before stop, publishes after stop.
    pending = (0.15, -1.2)
    n.set_active(False)
    assert sent[-1] == (0.0, 0.0), "stop must publish final zero"
    n.publish_cmd(*pending)
    assert sent[-1] == (0.0, 0.0) and all(c == (0.0, 0.0) for c in sent[1:]), sent

    # Race: stop requested while the callback is between compute and publish.
    n.set_active(True); sent.clear()
    n._publish_locked_orig = n._publish_locked
    started, release = threading.Event(), threading.Event()
    def slow_cb():
        started.set(); release.wait(2)
        n.publish_cmd(0.15, 0.3)
    t = threading.Thread(target=slow_cb); t.start()
    started.wait(2); n.set_active(False); release.set(); t.join()
    assert sent == [(0.0, 0.0)], sent

    # Shutdown stops and cancels subscriptions.
    n.set_active(True); sent.clear(); n.on_shutdown()
    assert sent[-1] == (0.0, 0.0)
    n.sub_image.unregister.assert_called_once(); n.sub_enable.unregister.assert_called_once()
    n.publish_cmd(0.1, 0.1); assert sent[-1] == (0.0, 0.0)
    print("PASS: stop authoritative (in-flight callback, race, shutdown)")

if __name__ == "__main__":
    test()
