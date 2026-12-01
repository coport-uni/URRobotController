# V6: servo path for LeRobot integration (LerobotUR7eAgent spec A02/A03).
# Kinematics read-back, 60 s servo hold, joint 1 +10 deg and back over
# servoJ at 20 Hz, then the command-timeout watchdog. Judges motion by
# RTDE read-back and by external camera frame differences.
# THIS SCRIPT MOVES THE ROBOT. Keep the e-stop within reach.
import math
import statistics
import sys
import threading
import time
from pathlib import Path

import cv2
import numpy as np
from cell_settings import cell_kwargs, default_robot_ip

from URRobotController import URRobotController

robot_ip = sys.argv[1] if len(sys.argv) > 1 else default_robot_ip

control_hz = 20.0
period = 1.0 / control_hz
hold_s = 60.0
joint_index = 0  # Joint 1 is the base joint.
travel_deg = 10.0
travel_s = 5.0  # 2 deg/s average: a deliberately slow first servo run.
# Hold at each end before grabbing frames; longer than the few hundred
# ms the RTSP-to-loopback pipeline lags behind the robot.
settle_s = 1.0
timeout_wait_s = 4.0

# External cameras fed by LerobotUR7eAgent scripts/camera/setup_camera.sh.
cameras = {
    "top_left": "/dev/video18",
    "top_right": "/dev/video19",
    "top_mid": "/dev/video20",
}
pixel_change_level = 25  # grey levels; below this is sensor noise
out_dir = Path(__file__).parent / "output" / "servo_v6"


def deg(values):
    return ", ".join(f"{math.degrees(v):+8.3f}" for v in values)


class FrameReader:
    """Keep the newest frame of every camera, read in background threads.

    Grabbing then costs no time, so taking evidence frames never pauses
    the 20 Hz servo stream (a pause trips the command timeout).
    """

    def __init__(self):
        self.latest = {}
        self.lock = threading.Lock()
        self.running = True
        self.threads = []
        for name, device in cameras.items():
            cap = cv2.VideoCapture(device, cv2.CAP_V4L2)
            if not cap.isOpened():
                raise RuntimeError(f"cannot open {name} ({device})")
            thread = threading.Thread(
                target=self._read_loop, args=(name, cap), daemon=True
            )
            thread.start()
            self.threads.append(thread)
        deadline = time.monotonic() + 5.0
        while len(self.latest) < len(cameras):
            if time.monotonic() > deadline:
                raise RuntimeError("cameras produced no frames")
            time.sleep(0.05)

    def _read_loop(self, name, cap):
        while self.running:
            ok, frame = cap.read()
            if ok:
                with self.lock:
                    self.latest[name] = frame
        cap.release()

    def grab(self, label):
        with self.lock:
            frames = dict(self.latest)
        grey = {}
        for name, frame in frames.items():
            cv2.imwrite(str(out_dir / f"{label}_{name}.jpg"), frame)
            grey[name] = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        return grey

    def close(self):
        self.running = False
        for thread in self.threads:
            thread.join(timeout=1.0)


def frame_change(before, after):
    """Return per camera (mean abs diff, % of pixels changed)."""
    result = {}
    for name in before:
        diff = cv2.absdiff(before[name], after[name])
        changed = float(np.mean(diff > pixel_change_level) * 100.0)
        result[name] = (float(np.mean(diff)), changed)
    return result


def print_change(label, change):
    parts = [
        f"{n} mean={m:.2f} changed={c:.2f}%" for n, (m, c) in change.items()
    ]
    print(f"  frames {label}: " + " | ".join(parts))


def stream(cell, waypoints):
    """Send waypoints at control_hz; return (call times, loop periods)."""
    call_times, periods = [], []
    next_tick = time.perf_counter()
    last = None
    for q in waypoints:
        start = time.perf_counter()
        if last is not None:
            periods.append(start - last)
        last = start
        cell.servo_j(q, period)
        call_times.append(time.perf_counter() - start)
        next_tick += period
        time.sleep(max(0.0, next_tick - time.perf_counter()))
    return call_times, periods


def report_timing(call_times, periods):
    print(
        f"  servo_j call  : mean {statistics.mean(call_times) * 1e3:.1f} ms, "
        f"max {max(call_times) * 1e3:.1f} ms"
    )
    print(
        f"  loop period   : mean {statistics.mean(periods) * 1e3:.1f} ms, "
        f"max {max(periods) * 1e3:.1f} ms (target {period * 1e3:.0f} ms)"
    )


def ramp(start, end, duration):
    """Cosine-blended joint waypoints from start to end."""
    steps = max(1, round(duration * control_hz))
    points = []
    for i in range(1, steps + 1):
        s = 0.5 - 0.5 * math.cos(math.pi * i / steps)
        points.append(
            [a + (b - a) * s for a, b in zip(start, end, strict=True)]
        )
    return points


out_dir.mkdir(parents=True, exist_ok=True)
reader = FrameReader()

with URRobotController(robot_ip, camera_enabled=False, **cell_kwargs) as cell:
    print(f"polyscope      : {cell.polyscope_version()}")
    print(f"robot mode     : {cell.robot_mode()}")
    print(f"safety status  : {cell.safety_status()}")
    print(f"remote control : {cell.remote_control()}")
    home = cell.joints()
    print(f"start [deg]    : {deg(home)}")

    print("\n--- kinematics read-back (no motion) ---")
    tcp = cell.tcp_pose()
    fk = cell.forward_kinematics(home)
    ik = cell.inverse_kinematics(tcp, home)
    fk_err = max(abs(a - b) for a, b in zip(fk[:3], tcp[:3], strict=True))
    ik_err = max(abs(a - b) for a, b in zip(ik, home, strict=True))
    print(f"  FK vs measured TCP position : {fk_err * 1e3:.3f} mm")
    print(f"  IK vs measured joints       : {ik_err:.6f} rad")
    cell.release_motion()
    timeouts_at_start = cell.servo_timeout_count

    print(f"\n--- A02: hold current pose over servoJ for {hold_s:.0f} s ---")
    frames_start = reader.grab("a02_start")
    hold = [home] * round(hold_s * control_hz)
    calls, periods = stream(cell, hold)
    held = cell.joints()
    frames_end = reader.grab("a02_end")
    report_timing(calls, periods)
    drift = max(abs(a - b) for a, b in zip(held, home, strict=True))
    print(f"  joint drift   : {drift:.6f} rad ({math.degrees(drift):.4f} deg)")
    print(f"  RTDE receive  : {cell.get_connection_report()['motion']}")
    print(f"  servo active  : {cell.servo_active()}")
    still = frame_change(frames_start, frames_end)
    print_change("start->end (stationary baseline)", still)

    print(f"\n--- A03: joint 1 {travel_deg:+.0f} deg and back over servoJ ---")
    target = list(home)
    target[joint_index] += math.radians(travel_deg)
    print(f"  target [deg]  : {deg(target)}")
    frames_before = reader.grab("a03_before")
    calls_out, periods_out = stream(
        cell,
        ramp(home, target, travel_s) + [target] * round(settle_s * control_hz),
    )
    reached = cell.joints()
    frames_after = reader.grab("a03_after")
    calls_back, periods_back = stream(
        cell,
        ramp(target, home, travel_s) + [home] * round(settle_s * control_hz),
    )
    last_command = time.monotonic()
    returned = cell.joints()
    frames_return = reader.grab("a03_return")
    report_timing(calls_out + calls_back, periods_out + periods_back)
    out_err = max(abs(a - b) for a, b in zip(reached, target, strict=True))
    back_err = max(abs(a - b) for a, b in zip(returned, home, strict=True))
    travelled = math.degrees(reached[joint_index] - home[joint_index])
    print(f"  reached [deg] : {deg(reached)}")
    print(f"  joint 1 moved : {travelled:+.4f} deg")
    for label, err in (("outbound", out_err), ("return  ", back_err)):
        print(f"  {label} error: {err:.6f} rad ({math.degrees(err):.4f} deg)")
    print_change(
        "before->after (moved)", frame_change(frames_before, frames_after)
    )
    print_change(
        "before->return (back)", frame_change(frames_before, frames_return)
    )

    streaming_timeouts = cell.servo_timeout_count - timeouts_at_start
    print(f"  timeouts while streaming: {streaming_timeouts} (expect 0)")

    print("\n--- command timeout watchdog (no new targets) ---")
    timeouts_before = cell.servo_timeout_count
    # Measured from the last servo_j of the return stream: frame grabs
    # take no time, so nothing else has run since.
    stopped_at = last_command
    while (
        cell.servo_active() and time.monotonic() - stopped_at < timeout_wait_s
    ):
        time.sleep(0.01)
    ended = time.monotonic() - stopped_at
    hold_at = cell.last_servo_stop_time - stopped_at
    print(
        f"  servoStop issued {hold_at:.3f} s after the last target "
        f"(command_timeout {cell.command_timeout} s)"
    )
    print(
        f"  session torn down {ended:.3f} s after it, "
        f"timeouts counted {cell.servo_timeout_count - timeouts_before}"
    )
    print(f"  servo active  : {cell.servo_active()}, mode {cell.mode()}")
    print(f"  final [deg]   : {deg(cell.joints())}")

reader.close()
print(f"\nframes saved under {out_dir}")
