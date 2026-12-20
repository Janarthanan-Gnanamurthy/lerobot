from lerobot.robots.so100_follower.so100_follower import SO100Follower
import pygame
import time

pygame.init() 
pygame.joystick.init()

if pygame.joystick.get_count() == 0:
    print("No gamepad detected!")
    exit()

gamepad = pygame.joystick.Joystick(0)
gamepad.init()
print("Gamepad initialized:", gamepad.get_name())

robot = SO100Follower(config = {
    "id": "my_so100_follower",
    "type": "gym_manipulator",
    "robot": {
        "type": "so100_follower_end_effector",
        "port": "COM3",
        "end_effector_bounds": {
            "min": [
                -1.0,
                -1.0,
                -1.0
            ],
            "max": [
                1.0,
                1.0,
                1.0
            ]
        },
        "end_effector_step_sizes": {
            "x": 0.025,
            "y": 0.025,
            "z": 0.025
        }
    },
    "teleop": {
        "type": "gamepad",
        "use_gripper": True
    },
    "name": "real_robot",
    "mode": None,
    "repo_id": None,
    "dataset_root": None,
    "task": "",
    "num_episodes": 2,
    "episode": 0,
    "pretrained_policy_name_or_path": None,
    "device": "cpu",
    "push_to_hub": True,
    "fps": 10,
    "features": {
        "observation.images.front": {
            "type": "VISUAL",
            "shape": [
                3,
                128,
                128
            ]
        },
        "observation.images.wrist": {
            "type": "VISUAL",
            "shape": [
                3,
                128,
                128
            ]
        },
        "observation.state": {
            "type": "STATE",
            "shape": [
                15
            ]
        },
        "action": {
            "type": "ACTION",
            "shape": [
                3
            ]
        }
    },
    "features_map": {
        "observation.images.front": "observation.images.side",
        "observation.images.wrist": "observation.images.wrist",
        "observation.state": "observation.state",
        "action": "action"
    },
    "reward_classifier_pretrained_path": None
})

try:
    while True:
        for event in pygame.event.get():
            if event.type == pygame.JOYBUTTONDOWN:
                print("Button pressed:", event.button)
                # Example: Map button 0 to open grip, 1 to close grip.
                if event.button == 0:
                    robot.open_grip()   # Replace with your command
                elif event.button == 1:
                    robot.close_grip()  # Replace with your command
            elif event.type == pygame.JOYAXISMOTION:
                # Read axes; adjust indices and scaling as needed
                axis0 = gamepad.get_axis(0)  # e.g., left/right for shoulder movement
                axis1 = gamepad.get_axis(1)  # e.g., up/down for elbow movement
                robot.move_shoulder(axis0)  # Replace with your command
                robot.move_elbow(axis1)     # Replace with your command
        time.sleep(0.05)
except KeyboardInterrupt:
    pass
finally:
    pygame.quit()
