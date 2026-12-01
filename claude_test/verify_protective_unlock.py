# V8: unlock_protective_stop() on the bench robot. Triggers a protective
# stop while the arm is standing still (ur_rtde triggerProtectiveStop),
# records whether an unlock 0.5 s after the stop is accepted (UR documents
# that early unlocks may be refused), triggers a second stop and unlocks
# it after 6 s, then proves motion control is back by holding the
# current pose over servo_j for one second. Finally repeats the stop
# in the middle of a stationary servo session and resumes after it.
# Triggers a protective stop; the arm does not travel.
import sys
import time

from cell_settings import cell_kwargs, default_robot_ip

from URRobotController import (
    ProgramError,
    ProtectiveStopError,
    URRobotController,
)

robot_ip = sys.argv[1] if len(sys.argv) > 1 else default_robot_ip

# Past any early-unlock refusal window.
unlock_wait_s = 6.0
control_hz = 20.0
hold_s = 1.0

with URRobotController(robot_ip, camera_enabled=False, **cell_kwargs) as cell:
    home = cell.joints()
    print(f"safety before : {cell.safety_status()}")

    cell.acquire_motion()
    assert cell._control is not None
    cell._control.triggerProtectiveStop()
    time.sleep(0.5)
    print(f"safety after trigger : {cell.safety_status()}")
    try:
        cell.check_protective_stop()
        print("check_protective_stop: did not raise (FAIL)")
    except ProtectiveStopError as exc:
        print(f"check_protective_stop raised: {exc}")
    try:
        cell.servo_j(home, 1.0 / control_hz)
        print("servo_j during stop: accepted (FAIL)")
    except ProtectiveStopError:
        print("servo_j during stop: refused with ProtectiveStopError")

    print("\n--- unlock 0.5 s after the stop ---")
    try:
        cell.unlock_protective_stop()
        print(f"early unlock: accepted, safety {cell.safety_status()}")
    except ProgramError as exc:
        print(f"early unlock refused: {exc} | reply: {exc.response!r}")

    cell.acquire_motion()
    cell._control.triggerProtectiveStop()
    time.sleep(0.5)
    print(f"\nsafety after second trigger : {cell.safety_status()}")
    time.sleep(unlock_wait_s)
    print(f"\n--- unlock after {unlock_wait_s:.0f} s ---")
    started = time.monotonic()
    cell.unlock_protective_stop()
    print(f"unlock accepted in {time.monotonic() - started:.2f} s")
    print(f"safety after unlock : {cell.safety_status()}")

    print("\n--- motion control restored ---")
    for _ in range(round(hold_s * control_hz)):
        cell.servo_j(home, 1.0 / control_hz)
        time.sleep(1.0 / control_hz)
    cell.servo_stop()
    drift = max(abs(a - b) for a, b in zip(cell.joints(), home, strict=True))
    print(f"servo hold after unlock: drift {drift:.6f} rad, mode {cell.mode()}")

    print("\n--- protective stop in the middle of a servo session ---")
    for _ in range(round(hold_s * control_hz)):
        cell.servo_j(home, 1.0 / control_hz)
        time.sleep(1.0 / control_hz)
    print(f"session open: servo_active {cell.servo_active()}")
    with cell._servo_lock:
        cell._control.triggerProtectiveStop()
    time.sleep(0.5)
    print(f"safety : {cell.safety_status()}")
    try:
        cell.servo_j(home, 1.0 / control_hz)
        print("servo_j after mid-session stop: accepted (FAIL)")
    except ProtectiveStopError as exc:
        print(f"servo_j after mid-session stop raised: {exc}")
    print(f"servo_active {cell.servo_active()}, mode {cell.mode()}")
    time.sleep(unlock_wait_s)
    cell.unlock_protective_stop()
    print(f"unlocked, safety {cell.safety_status()}")
    for _ in range(round(hold_s * control_hz)):
        cell.servo_j(home, 1.0 / control_hz)
        time.sleep(1.0 / control_hz)
    cell.servo_stop()
    drift = max(abs(a - b) for a, b in zip(cell.joints(), home, strict=True))
    print(f"servo resumed: drift {drift:.6f} rad, mode {cell.mode()}")
