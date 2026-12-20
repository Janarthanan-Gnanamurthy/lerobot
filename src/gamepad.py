"""
Drive an SO100 / SO101 follower arm joint by joint with a gamepad (Xbox-style layout).

    python src/gamepad.py --port COM3
    python src/gamepad.py --robot so101 --port COM3 --id my_arm

Controls:
    Left stick  X / Y   shoulder_pan / shoulder_lift
    Right stick Y       elbow_flex
    Right stick X       wrist_roll
    LB / RB             wrist_flex down / up
    A (hold)            open gripper
    B (hold)            close gripper
    Start               go back to the pose the arm was in when the script started
    Back or Ctrl+C      quit (the arm returns to the start pose first, then torque is released)

Axis/button numbers are for an Xbox controller under pygame 2. Run with --debug to print raw
values if your pad is numbered differently, then edit AXES / BUTTONS below.
"""

import argparse
import time

import pygame

from lerobot.robots.so100_follower import SO100Follower, SO100FollowerConfig
from lerobot.robots.so101_follower import SO101Follower, SO101FollowerConfig

ROBOTS = {
    "so100": (SO100Follower, SO100FollowerConfig),
    "so101": (SO101Follower, SO101FollowerConfig),
}

AXES = {"left_x": 0, "left_y": 1, "right_x": 2, "right_y": 3}
BUTTONS = {"a": 0, "b": 1, "lb": 4, "rb": 5, "back": 6, "start": 7}

# (joint, axis, sign). Flip a sign if a joint moves the wrong way.
STICK_MAP = [
    ("shoulder_pan", "left_x", 1.0),
    ("shoulder_lift", "left_y", 1.0),
    ("elbow_flex", "right_y", 1.0),
    ("wrist_roll", "right_x", 1.0),
]

JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
# Joint targets are in lerobot's normalized units: -100..100 for the body, 0..100 for the gripper.
LIMITS = {j: (-100.0, 100.0) for j in JOINTS}
LIMITS["gripper"] = (0.0, 100.0)

DEADZONE = 0.15


def clamp(value, lo, hi):
    return max(lo, min(hi, value))


def read_axis(pad, name):
    idx = AXES[name]
    if idx >= pad.get_numaxes():
        return 0.0
    value = pad.get_axis(idx)
    return 0.0 if abs(value) < DEADZONE else value


def pressed(pad, name):
    idx = BUTTONS[name]
    return idx < pad.get_numbuttons() and pad.get_button(idx)


def compute_targets(targets, pad, dt, speed, gripper_speed):
    """New joint targets from the current stick/button state."""
    new = dict(targets)
    for joint, axis, sign in STICK_MAP:
        new[joint] += sign * read_axis(pad, axis) * speed * dt
    if pressed(pad, "rb"):
        new["wrist_flex"] += speed * dt
    if pressed(pad, "lb"):
        new["wrist_flex"] -= speed * dt
    if pressed(pad, "a"):
        new["gripper"] += gripper_speed * dt
    if pressed(pad, "b"):
        new["gripper"] -= gripper_speed * dt
    return {j: clamp(v, *LIMITS[j]) for j, v in new.items()}


def send(robot, targets):
    """Send targets and return what was actually sent (it may be clipped by max_relative_target)."""
    sent = robot.send_action({f"{j}.pos": v for j, v in targets.items()})
    return {j: sent.get(f"{j}.pos", v) for j, v in targets.items()}


def move_smoothly(robot, start, goal, seconds=2.0, fps=30):
    steps = max(1, int(seconds * fps))
    current = start
    for i in range(1, steps + 1):
        frac = i / steps
        current = send(robot, {j: start[j] + (goal[j] - start[j]) * frac for j in JOINTS})
        time.sleep(1 / fps)
    return current


def read_joints(robot):
    obs = robot.get_observation()
    return {j: float(obs[f"{j}.pos"]) for j in JOINTS}


def init_gamepad():
    pygame.init()
    pygame.joystick.init()
    if pygame.joystick.get_count() == 0:
        raise SystemExit("No gamepad detected. Plug it in and try again.")
    pad = pygame.joystick.Joystick(0)
    pad.init()
    print(f"Gamepad: {pad.get_name()} ({pad.get_numaxes()} axes, {pad.get_numbuttons()} buttons)")
    return pad


def debug_gamepad(pad):
    print("Printing raw gamepad values, Ctrl+C to stop.")
    try:
        while True:
            pygame.event.pump()
            axes = " ".join(f"{pad.get_axis(i):+.2f}" for i in range(pad.get_numaxes()))
            buttons = [i for i in range(pad.get_numbuttons()) if pad.get_button(i)]
            print(f"axes: {axes} | buttons down: {buttons}    ", end="\r")
            time.sleep(0.05)
    except KeyboardInterrupt:
        print()


def run(robot, pad, fps, speed, gripper_speed):
    home = read_joints(robot)
    targets = dict(home)
    print("Ready. Back or Ctrl+C to quit.")
    dt = 1 / fps
    start_was_down = False
    try:
        while True:
            loop_start = time.perf_counter()
            pygame.event.pump()

            if pressed(pad, "back"):
                break

            start_down = pressed(pad, "start")
            if start_down and not start_was_down:
                print("Going back to start pose...")
                targets = move_smoothly(robot, targets, home, fps=fps)
            start_was_down = start_down

            new_targets = compute_targets(targets, pad, dt, speed, gripper_speed)
            if new_targets != targets:
                targets = send(robot, new_targets)

            time.sleep(max(0.0, dt - (time.perf_counter() - loop_start)))
    except KeyboardInterrupt:
        pass

    print("Returning to start pose before releasing torque...")
    try:
        move_smoothly(robot, targets, home, fps=fps)
    except KeyboardInterrupt:
        pass


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--robot", choices=ROBOTS, default="so100")
    parser.add_argument("--port", default="COM3")
    parser.add_argument(
        "--id",
        default=None,
        help="calibration id; leave unset to reuse the calibration the lias/ scripts use",
    )
    parser.add_argument("--fps", type=int, default=30)
    parser.add_argument("--speed", type=float, default=40.0, help="joint speed at full stick, units/s")
    parser.add_argument("--gripper-speed", type=float, default=60.0, help="gripper speed, units/s")
    parser.add_argument(
        "--max-step",
        type=float,
        default=10.0,
        help="max distance a target may be from the current position (safety); 0 disables",
    )
    parser.add_argument("--debug", action="store_true", help="only print raw gamepad values")
    args = parser.parse_args()

    pad = init_gamepad()
    if args.debug:
        debug_gamepad(pad)
        pygame.quit()
        return

    robot_cls, config_cls = ROBOTS[args.robot]
    config = config_cls(port=args.port, id=args.id, max_relative_target=args.max_step or None)
    robot = robot_cls(config)
    robot.connect()
    try:
        run(robot, pad, args.fps, args.speed, args.gripper_speed)
    finally:
        robot.disconnect()
        pygame.quit()
        print("Disconnected.")


if __name__ == "__main__":
    main()
