#!/usr/bin/env python3
"""
An intuitive gesture controller to move a robot by mapping wrist position.
"""

import cv2
import mediapipe as mp
from robot_controller import RobotController
from config import robot_config

import math

robot_controller = RobotController()

# --- 1. CALIBRATION & CONFIGURATION ---
# TODO: Adjust these values to match your setup!

# a. Camera Control Volume (normalized 0.0 -> 1.0)
# Define a rectangle in your camera's view where you will control the robot.
# (x_min, y_min) is top-left, (x_max, y_max) is bottom-right.
CAM_X_MIN = 0.2
CAM_Y_MIN = 0.2
CAM_X_MAX = 0.8
CAM_Y_MAX = 0.8

# b. Robot Workspace (in millimeters)
# Define the robot's physical reachable area that corresponds to the camera volume.
# For a robot on a table: X is left/right, Y is up/down, Z is forward/backward.
# We will map Camera-X to Robot-X and Camera-Y to Robot-Z.
ROBOT_X_MIN = 0 # -100
ROBOT_X_MAX = 100 # 100
ROBOT_Z_MIN = 90   # 30 Closest to the base
ROBOT_Z_MAX = 370  # 370  Furthest from the base
ROBOT_Y_CONST = 100 # Keep the robot at a constant height

# c. Gripper Control
# Physical distance between thumb and index finger (in camera's normalized units)
GRIPPER_DIST_MIN = 0.05  # Fingers touching
GRIPPER_DIST_MAX = 0.25  # Fingers wide apart
GRIPPER_PCT_MIN = 0      # Gripper fully closed
GRIPPER_PCT_MAX = 100    # Gripper fully open

# --- 2. MOCK ROBOT CONTROLLER ---
# This class simulates a real robot controller for testing purposes.
class MockRobotController:
    """A mock robot controller that prints commands instead of sending them."""
    def move_to_position(self, x, y, z):
        """Prints the target cartesian coordinates."""

        is_valid, msg = robot_controller.kinematics.is_cartesian_target_valid(x, z)
        if is_valid:
            sl_target, ef_target = robot_controller.kinematics.inverse_kinematics(x, z)
            target_positions = {
                "shoulder_lift": sl_target,
                "elbow_flex": ef_target
            }
            sl_change = sl_target - robot_controller.positions_deg["shoulder_lift"]
            ef_change = ef_target - robot_controller.positions_deg["elbow_flex"]
            target_positions["wrist_flex"] = robot_controller.positions_deg["wrist_flex"] - (sl_change - ef_change)

            robot_controller.set_joints_absolute(target_positions, True)
        print(f"🤖 COMMAND: Move to (X={x:.1f}, Y={y:.1f}, Z={z:.1f}) mm")

    def set_gripper(self, percentage):
        """Prints the target gripper percentage."""
        min = -42
        max = 95
        robot_controller.set_joints_absolute({'gripper': min + percentage * (max - min) / 100})
        # robot_controller.increment_joints_by_delta({'gripper': 3.0})
        print(f"🤏 COMMAND: Set gripper to {percentage:.0f}%")

# Helper function for linear mapping (interpolation)
def map_value(value, from_min, from_max, to_min, to_max):
    """Maps a value from one range to another."""
    # Clamp the value to the source range
    value = max(from_min, min(value, from_max))
    # Calculate the percentage
    from_span = from_max - from_min
    to_span = to_max - to_min
    value_scaled = float(value - from_min) / float(from_span)
    # Apply the percentage to the target range
    return to_min + (value_scaled * to_span)


# --- 3. MAIN GESTURE DETECTION LOGIC ---
def main():
    """Main function to run the intuitive gesture control."""
    # Initialize robot and MediaPipe
    robot = MockRobotController()
    mp_hands = mp.solutions.hands
    hands = mp_hands.Hands(max_num_hands=1, min_detection_confidence=0.7)
    mp_drawing = mp.solutions.drawing_utils

    cap = cv2.VideoCapture(0)
    if not cap.isOpened():
        print("Error: Could not open webcam.")
        return

    # Initialize smoothing for gripper control
    last_gripper_pct = None
    smoothing_factor = 0.75  # You can adjust this factor between 0 and 1

    # Initialize smoothing for X/Z cartesian movement
    last_robot_x = None
    last_robot_z = None
    pos_smoothing_factor = 0.80  # 0..1, higher = smoother/slower

    print("🚀 Starting Intuitive Control. Move your hand in the green box. Press 'ESC' to exit.")

    while cap.isOpened():
        success, image = cap.read()
        if not success: continue

        # Flip for mirror view and get frame dimensions
        image = cv2.flip(image, 1)
        frame_h, frame_w, _ = image.shape

        # Draw the control volume on the screen for visual feedback
        cv2.rectangle(
            image,
            (int(CAM_X_MIN * frame_w), int(CAM_Y_MIN * frame_h)),
            (int(CAM_X_MAX * frame_w), int(CAM_Y_MAX * frame_h)),
            (0, 255, 0), 2
        )

        # Process image
        rgb_image = cv2.cvtColor(image, cv2.COLOR_BGR2RGB)
        results = hands.process(rgb_image)

        if results.multi_hand_landmarks:
            hand_landmarks = results.multi_hand_landmarks[0]
            mp_drawing.draw_landmarks(image, hand_landmarks, mp_hands.HAND_CONNECTIONS)

            # --- WRIST POSITION FOR ROBOT MOVEMENT ---
            wrist = hand_landmarks.landmark[mp_hands.HandLandmark.WRIST]
            
            # Map wrist's normalized (x,y) to robot's physical (X,Z)
            robot_x = map_value(wrist.x, CAM_X_MIN, CAM_X_MAX, ROBOT_X_MIN, ROBOT_X_MAX)
            robot_z = map_value(wrist.y, CAM_Y_MIN, CAM_Y_MAX, ROBOT_Z_MAX, ROBOT_Z_MIN) # Invert Y for Z

            # Apply exponential smoothing to X/Z to reduce choppiness
            if last_robot_x is None:
                last_robot_x = robot_x
            else:
                robot_x = pos_smoothing_factor * last_robot_x + (1 - pos_smoothing_factor) * robot_x
                last_robot_x = robot_x

            if last_robot_z is None:
                last_robot_z = robot_z
            else:
                robot_z = pos_smoothing_factor * last_robot_z + (1 - pos_smoothing_factor) * robot_z
                last_robot_z = robot_z
            
            # Send movement command
            robot.move_to_position(robot_x, ROBOT_Y_CONST, robot_z)

            # --- FINGER DISTANCE FOR GRIPPER CONTROL ---
            thumb_tip = hand_landmarks.landmark[mp_hands.HandLandmark.THUMB_TIP]
            index_tip = hand_landmarks.landmark[mp_hands.HandLandmark.INDEX_FINGER_TIP]
            
            # Calculate distance
            finger_dist = math.hypot(thumb_tip.x - index_tip.x, thumb_tip.y - index_tip.y)
            
            # Map distance to gripper percentage
            gripper_pct = map_value(finger_dist, GRIPPER_DIST_MIN, GRIPPER_DIST_MAX, GRIPPER_PCT_MIN, GRIPPER_PCT_MAX)
            
            # Apply smoothing to reduce vibration
            if last_gripper_pct is None:
                last_gripper_pct = gripper_pct
            else:
                gripper_pct = smoothing_factor * last_gripper_pct + (1 - smoothing_factor) * gripper_pct
                last_gripper_pct = gripper_pct
            
            # Send gripper command
            robot.set_gripper(gripper_pct)
            last_gripper_pct = gripper_pct  # Update last gripper percentage

            # Display info on screen
            cv2.putText(image, f"Robot X: {robot_x:.1f}mm Z: {robot_z:.1f}mm", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
            cv2.putText(image, f"Gripper: {gripper_pct:.0f}%", (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)


        cv2.imshow('Intuitive Robot Control', image)
        if cv2.waitKey(5) & 0xFF == 27: break

    cap.release()
    cv2.destroyAllWindows()

if __name__ == "__main__":
    main()