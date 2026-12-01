# V7: latest-wins gripper worker (gripper_set_target) on the Hand-E.
# Checks that the call returns without waiting, that a burst of targets
# only drives the newest one, and that a repeated target is not resent.
# Records every target the worker actually sent by wrapping
# gripper_move on the instance. Ends with the fingers closed.
# THIS SCRIPT MOVES THE FINGERS.
import sys
import time

from cell_settings import cell_kwargs, default_robot_ip

from URRobotController import URRobotController

robot_ip = sys.argv[1] if len(sys.argv) > 1 else default_robot_ip

open_target = 0
closed_target = 255
burst = [249, 128, 3, 200, 60]
# The Hand-E end stops read POS 3 and 249 (V3), and V3 measured
# arrival within 6 counts.
position_tolerance = 8
settle_timeout = 5.0
poll_s = 0.05


def wait_settled(cell, target, label):
    """Wait for PRE to echo the target, then for OBJ to leave 0 (moving).

    Same order as URRobotController._wait_gripper_settled: polling OBJ
    before the echo reads the previous move's status.
    """
    started = time.monotonic()
    while time.monotonic() - started < settle_timeout:
        if cell.gripper_get("PRE") == target:
            break
        time.sleep(poll_s)
    while time.monotonic() - started < settle_timeout:
        if cell.gripper_get("OBJ") != 0:
            break
        time.sleep(poll_s)
    elapsed = time.monotonic() - started
    pos = cell.gripper_position()
    obj = cell.gripper_get("OBJ")
    print(f"  {label}: POS {pos}, OBJ {obj}, {elapsed:.2f} s")
    return pos


def expect(label, pos, target_pos):
    ok = abs(pos - target_pos) <= position_tolerance
    print(f"  {label}: {'PASS' if ok else 'FAIL'} (|{pos} - {target_pos}|)")
    return ok


with URRobotController(robot_ip, camera_enabled=False, **cell_kwargs) as cell:
    sent = []
    original_move = cell.gripper_move

    def recording_move(position, *args, **kwargs):
        sent.append(position)
        return original_move(position, *args, **kwargs)

    cell.gripper_move = recording_move

    for name in ("STA", "POS", "OBJ", "FLT"):
        print(f"start {name}: {cell.gripper_get(name)}")
    results = []

    print("\n--- non-blocking open ---")
    started = time.perf_counter()
    cell.gripper_set_target(open_target)
    call_ms = (time.perf_counter() - started) * 1e3
    print(f"  gripper_set_target returned in {call_ms:.2f} ms")
    pos = wait_settled(cell, open_target, "after open")
    results.append(expect("open (POS 3 is the open end stop)", pos, 3))

    print(f"\n--- burst {burst}, written back to back ---")
    sent.clear()
    started = time.perf_counter()
    for target in burst:
        cell.gripper_set_target(target)
    burst_ms = (time.perf_counter() - started) * 1e3
    print(f"  {len(burst)} calls returned in {burst_ms:.2f} ms")
    pos = wait_settled(cell, burst[-1], "after burst")
    print(f"  targets actually sent: {sent}")
    results.append(expect("newest target reached", pos, burst[-1]))
    results.append(sent[-1] == burst[-1])
    print(f"  last sent is newest: {sent[-1] == burst[-1]}")
    print(f"  skipped targets: {len(burst) - len(sent)} of {len(burst)}")

    print("\n--- repeated target is not resent ---")
    sent.clear()
    cell.gripper_set_target(burst[-1])
    time.sleep(0.5)
    print(f"  targets sent for a repeat of {burst[-1]}: {sent}")
    results.append(sent == [])

    print("\n--- close ---")
    cell.gripper_set_target(closed_target)
    pos = wait_settled(cell, closed_target, "after close")
    cell.stop_gripper_worker()
    print(f"  worker error: {cell.gripper_worker_error}")
    results.append(cell.gripper_worker_error is None)

    print(f"\nall checks: {'PASS' if all(results) else 'FAIL'} {results}")
