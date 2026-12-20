import pygame
import sys
import time
from robot_controller import RobotController
from config import robot_config

robot_controller = RobotController()

# Initialize pygame and joystick
pygame.init()
if pygame.joystick.get_count() == 0:
    print("No gamepad connected.")
    pygame.quit()
    sys.exit()

joystick = pygame.joystick.Joystick(0)
joystick.init()

print(f"Gamepad: {joystick.get_name()} initialized.")


def handle_axis_motion(axis, value):
    """Handle axis movement with proportional mapping and smoothing."""
    # Deadzone to avoid jitter
    deadzone = 0.15
    if abs(value) < deadzone:
        return

    # Scale factors per axis
    rotate_scale_deg = 1.5   # deg per tick
    forward_scale_mm = 1.0   # mm per tick
    updown_scale_mm = 1.0    # mm per tick
    wrist_roll_scale_deg = 2.0 # deg per tick

    if axis == 0:  # left/right base rotation
        robot_controller.execute_intuitive_move(
            rotate_robot_left_angle= -value * rotate_scale_deg,
            use_interpolation=True,
        )

    elif axis == 1:  # forward/backward
        robot_controller.execute_intuitive_move(
            move_gripper_forward_mm= -value * forward_scale_mm,
            use_interpolation=True,
        )
    
    elif axis == 2:  # gripper roll
        robot_controller.execute_intuitive_move(
            rotate_gripper_counterclockwise_angle= -value * wrist_roll_scale_deg,
            use_interpolation=True,
        )
        
    elif axis == 3:  # up/down
        robot_controller.execute_intuitive_move(
            move_gripper_up_mm= -value * updown_scale_mm,
            use_interpolation=True,
        )


def handle_button_down(button):
    """Map button presses to robot actions."""
    if button == 0:
        print("Button A pressed: Start robot")
        robot_controller.increment_joints_by_delta({'gripper': 3.0})
    elif button == 1:
        print("Button B pressed: Stop robot")
        robot_controller.increment_joints_by_delta({'gripper': -3.0})
    elif button == 2:
        print("Button X pressed: Preset 1")
        robot_controller.apply_named_preset("1")
    elif button == 3:
        print("Button Y pressed: Preset 2")
        robot_controller.apply_named_preset("2")
    elif button == 4:
        print("Left Bumper pressed: Preset 3")
        robot_controller.execute_intuitive_move(tilt_gripper_down_angle=-3)
    elif button == 5:
        print("Right Bumper pressed: Preset 4")
        robot_controller.execute_intuitive_move(tilt_gripper_down_angle=3)
    elif button == 6:
        print("Back button pressed: Camera snapshot")
        robot_controller.increment_joints_by_delta({'gripper': -3.0})
    elif button == 7:
        print("Start button pressed: Emergency stop")
        robot_controller.increment_joints_by_delta({'gripper': 3.0})

    # Add more mappings as needed


def gamepad_control_loop():
    try:
        while True:
            for event in pygame.event.get():
                if event.type == pygame.JOYAXISMOTION:
                    handle_axis_motion(event.axis, event.value)
                elif event.type == pygame.JOYBUTTONDOWN:
                    handle_button_down(event.button)
                elif event.type == pygame.QUIT:
                    pygame.quit()
                    sys.exit()
            # Higher polling rate for smoother control
            time.sleep(0.02)
    except KeyboardInterrupt:
        pygame.quit()
        sys.exit()


if __name__ == "__main__":
    gamepad_control_loop()
