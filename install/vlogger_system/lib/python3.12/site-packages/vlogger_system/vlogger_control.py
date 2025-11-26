#!/usr/bin/env python
"""
TM5-900 Indoor Vlogger System

This system uses the TM5-900 robot arm as an automated vlogger that:
1. Holds a GoPro camera (with stick)
2. Detects and tracks human face/skeleton
3. Keeps the human centered in the camera frame
4. Maintains a fixed distance from the human
5. Responds to finger gestures:
   - 1 finger: Move closer
   - 5 fingers: Back up
"""

import rclpy
from rclpy.node import Node
import time
import sys
import math
import numpy as np
import cv2
from collections import deque

# Dynamically determine Python version for tm_msgs path
python_version = f"python{sys.version_info.major}.{sys.version_info.minor}"
tm_msgs_path = f'/home/robot/colcon_ws/install/tm_msgs/lib/{python_version}/site-packages'
sys.path.append(tm_msgs_path)

try:
    from tm_msgs.srv import SendScript, SetIO
    from tm_msgs.msg import FeedbackState
except ImportError:
    print("WARNING: tm_msgs not found. Make sure tm_msgs package is installed.")
    print(f"Looked in: {tm_msgs_path}")
    raise

from sensor_msgs.msg import Image
from cv_bridge import CvBridge

# Try to import MediaPipe for hand detection
try:
    import mediapipe as mp
    MEDIAPIPE_AVAILABLE = True
except ImportError:
    print("WARNING: MediaPipe not available. Gesture recognition will be disabled.")
    print("Install with: pip install mediapipe")
    MEDIAPIPE_AVAILABLE = False


# ==============================================================================
# Camera Calibration Settings (from cube_stacker_logic.py)
# ==============================================================================
CAMERA_MATRIX = np.array([
    [2711.03, 0.0,     1332.58],
    [0.0,     2709.31, 1013.72],
    [0.0,     0.0,     1.0    ]
], dtype=np.float32)

DIST_COEFFS = np.array([0.09845879, -0.89589613, -0.00460501, 0.00533473, 4.41194115], dtype=np.float32)


class VloggerController(Node):
    def __init__(self):
        super().__init__('vlogger_controller')

        # Image subscriber
        self.subscription = self.create_subscription(
            Image,
            'techman_image',
            self.image_callback,
            10)

        self.bridge = CvBridge()

        # Image center (target position for human)
        self.image_center_x = CAMERA_MATRIX[0, 2]  # cx = 1332.58
        self.image_center_y = CAMERA_MATRIX[1, 2]  # cy = 1013.72

        # Tracking parameters
        self.current_human_pos = None  # (x, y) in image coordinates
        self.target_distance = 800.0  # mm - desired distance from human
        self.min_distance = 500.0  # mm
        self.max_distance = 1200.0  # mm

        # Distance estimation using face size (monocular vision)
        # Average human face width: ~150mm
        # Using similar triangles: face_size_pixels = (face_width_mm * focal_length) / distance_mm
        self.average_face_width_mm = 150.0  # mm - average adult face width
        self.target_face_size = 400.0  # pixels - target face size for good framing
        self.face_size_tolerance = 100.0  # pixels - acceptable variation
        self.auto_distance_adjust = True  # Enable automatic distance adjustment based on face size

        # Movement parameters
        self.centering_threshold = 50  # pixels - if human is within this, don't move
        self.movement_scale = 0.3  # Scale factor for movement (prevent overshooting)
        self.min_movement = 10.0  # mm - minimum movement to execute

        # Current robot position (initialize at starting position)
        self.current_x = 230.0
        self.current_y = 230.0
        self.current_z = 800.0  # Starting height for vlogging
        self.current_rx = -180.0
        self.current_ry = 0.0
        self.current_rz = 0.0

        # Face detection (OpenCV Haar Cascade)
        cascade_path = cv2.data.haarcascades + 'haarcascade_frontalface_default.xml'
        self.face_cascade = cv2.CascadeClassifier(cascade_path)

        # Hand detection and gesture recognition (MediaPipe)
        self.gesture_mode = MEDIAPIPE_AVAILABLE
        if self.gesture_mode:
            self.mp_hands = mp.solutions.hands
            self.hands = self.mp_hands.Hands(
                static_image_mode=False,
                max_num_hands=1,
                min_detection_confidence=0.5,
                min_tracking_confidence=0.5
            )
            self.mp_drawing = mp.solutions.drawing_utils

        # Gesture commands (with debouncing)
        self.last_gesture = None
        self.gesture_cooldown = 2.0  # seconds
        self.last_gesture_time = 0.0

        # Smoothing for human position
        self.position_history = deque(maxlen=5)  # Average last 5 positions

        # Control loop timer (10 Hz)
        self.control_timer = self.create_timer(0.1, self.control_loop)
        self.last_move_time = time.time()

        self.get_logger().info('==============================================')
        self.get_logger().info('  TM5-900 VLOGGER CONTROLLER INITIALIZED')
        self.get_logger().info('==============================================')
        self.get_logger().info(f'Image center: ({self.image_center_x:.1f}, {self.image_center_y:.1f})')
        self.get_logger().info(f'Target distance: {self.target_distance:.1f}mm')
        self.get_logger().info(f'Gesture recognition: {"ENABLED" if self.gesture_mode else "DISABLED"}')

    def image_callback(self, data):
        """Process incoming image to detect human and gestures"""
        try:
            # Convert ROS Image to OpenCV
            cv_image = self.bridge.imgmsg_to_cv2(data, desired_encoding='bgr8')

            # Create display image
            display_image = cv_image.copy()

            # Detect face
            human_detected, human_x, human_y, face_size = self.detect_human(cv_image, display_image)

            if human_detected:
                # Update position with smoothing
                self.position_history.append((human_x, human_y, face_size))

                # Calculate smoothed position
                if len(self.position_history) >= 3:
                    avg_x = np.mean([p[0] for p in self.position_history])
                    avg_y = np.mean([p[1] for p in self.position_history])
                    avg_size = np.mean([p[2] for p in self.position_history])
                    self.current_human_pos = (avg_x, avg_y, avg_size)
                else:
                    self.current_human_pos = (human_x, human_y, face_size)

                # Draw target center
                cv2.circle(display_image,
                          (int(self.image_center_x), int(self.image_center_y)),
                          10, (0, 255, 0), 2)
                cv2.line(display_image,
                        (int(self.image_center_x) - 20, int(self.image_center_y)),
                        (int(self.image_center_x) + 20, int(self.image_center_y)),
                        (0, 255, 0), 2)
                cv2.line(display_image,
                        (int(self.image_center_x), int(self.image_center_y) - 20),
                        (int(self.image_center_x), int(self.image_center_y) + 20),
                        (0, 255, 0), 2)

                # Calculate offset from center
                offset_x = human_x - self.image_center_x
                offset_y = human_y - self.image_center_y

                # Display tracking info
                cv2.putText(display_image, f"Offset: ({offset_x:.0f}, {offset_y:.0f})",
                          (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
                cv2.putText(display_image, f"Face size: {face_size:.0f}px (target: {self.target_face_size:.0f})",
                          (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)

                # Show auto-distance status
                auto_status = "AUTO" if self.auto_distance_adjust else "MANUAL"
                status_color = (0, 255, 255) if self.auto_distance_adjust else (255, 255, 0)
                cv2.putText(display_image, f"Distance: {auto_status}",
                          (10, 90), cv2.FONT_HERSHEY_SIMPLEX, 0.7, status_color, 2)
            else:
                self.current_human_pos = None
                cv2.putText(display_image, "NO HUMAN DETECTED",
                          (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 0, 255), 2)

            # Detect gestures (if enabled)
            if self.gesture_mode:
                gesture = self.detect_gesture(cv_image, display_image)
                if gesture:
                    cv2.putText(display_image, f"Gesture: {gesture}",
                              (10, 120), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 0, 255), 2)

            # Display image
            cv2.imshow('Vlogger View', display_image)
            cv2.waitKey(1)

        except Exception as e:
            self.get_logger().error(f'Error in image callback: {str(e)}')

    def detect_human(self, image, display_image):
        """
        Detect human face in the image.
        Returns: (detected, center_x, center_y, face_size)
        """
        # Convert to grayscale for face detection
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)

        # Detect faces
        faces = self.face_cascade.detectMultiScale(
            gray,
            scaleFactor=1.1,
            minNeighbors=5,
            minSize=(100, 100)
        )

        if len(faces) > 0:
            # Use the largest face (closest person)
            largest_face = max(faces, key=lambda f: f[2] * f[3])
            x, y, w, h = largest_face

            # Calculate center
            center_x = x + w / 2
            center_y = y + h / 2

            # Face size (width as proxy for distance)
            face_size = w

            # Draw rectangle and center point
            cv2.rectangle(display_image, (x, y), (x + w, y + h), (255, 0, 0), 3)
            cv2.circle(display_image, (int(center_x), int(center_y)), 5, (0, 0, 255), -1)

            # Draw line from face to center
            cv2.line(display_image,
                    (int(center_x), int(center_y)),
                    (int(self.image_center_x), int(self.image_center_y)),
                    (255, 255, 0), 2)

            return True, center_x, center_y, face_size

        return False, 0, 0, 0

    def detect_gesture(self, image, display_image):
        """
        Detect hand gestures using MediaPipe.
        Returns: "CLOSER" (1 finger), "BACKUP" (5 fingers), or None
        """
        if not self.gesture_mode:
            return None

        # Check cooldown
        current_time = time.time()
        if current_time - self.last_gesture_time < self.gesture_cooldown:
            return self.last_gesture

        # Convert to RGB for MediaPipe
        rgb_image = cv2.cvtColor(image, cv2.COLOR_BGR2RGB)
        results = self.hands.process(rgb_image)

        if results.multi_hand_landmarks:
            for hand_landmarks in results.multi_hand_landmarks:
                # Draw hand landmarks
                self.mp_drawing.draw_landmarks(
                    display_image,
                    hand_landmarks,
                    self.mp_hands.HAND_CONNECTIONS
                )

                # Count extended fingers
                fingers_up = self.count_fingers(hand_landmarks)

                gesture = None
                if fingers_up == 1:
                    gesture = "CLOSER"
                    self.last_gesture = gesture
                    self.last_gesture_time = current_time
                    self.get_logger().info('👆 Gesture detected: MOVE CLOSER')
                elif fingers_up == 5:
                    gesture = "BACKUP"
                    self.last_gesture = gesture
                    self.last_gesture_time = current_time
                    self.get_logger().info('🖐️ Gesture detected: BACK UP')

                return gesture

        return None

    def count_fingers(self, hand_landmarks):
        """
        Count number of extended fingers.
        Returns: 0-5
        """
        # Finger tip and PIP joint indices
        finger_tips = [
            self.mp_hands.HandLandmark.THUMB_TIP,
            self.mp_hands.HandLandmark.INDEX_FINGER_TIP,
            self.mp_hands.HandLandmark.MIDDLE_FINGER_TIP,
            self.mp_hands.HandLandmark.RING_FINGER_TIP,
            self.mp_hands.HandLandmark.PINKY_TIP
        ]

        finger_pips = [
            self.mp_hands.HandLandmark.THUMB_IP,
            self.mp_hands.HandLandmark.INDEX_FINGER_PIP,
            self.mp_hands.HandLandmark.MIDDLE_FINGER_PIP,
            self.mp_hands.HandLandmark.RING_FINGER_PIP,
            self.mp_hands.HandLandmark.PINKY_PIP
        ]

        fingers_up = 0

        for i, (tip, pip) in enumerate(zip(finger_tips, finger_pips)):
            tip_y = hand_landmarks.landmark[tip].y
            pip_y = hand_landmarks.landmark[pip].y

            # Finger is up if tip is above PIP joint
            if tip_y < pip_y:
                fingers_up += 1

        return fingers_up

    def control_loop(self):
        """
        Main control loop - runs at 10 Hz.
        Calculates and executes robot movements to track human.
        """
        if self.current_human_pos is None:
            return

        human_x, human_y, face_size = self.current_human_pos

        # Calculate offset from center
        offset_x = human_x - self.image_center_x
        offset_y = human_y - self.image_center_y
        distance_from_center = math.sqrt(offset_x**2 + offset_y**2)

        # Check if centering is needed
        needs_centering = distance_from_center > self.centering_threshold

        # Check for gesture commands
        gesture_command = self.process_gesture_command()

        # Only move if needed (either centering or gesture command)
        if needs_centering or gesture_command:
            # Calculate new robot position
            new_x, new_y, new_z = self.calculate_new_position(
                offset_x, offset_y, face_size, gesture_command
            )

            # Check if movement is significant enough
            move_distance = math.sqrt(
                (new_x - self.current_x)**2 +
                (new_y - self.current_y)**2 +
                (new_z - self.current_z)**2
            )

            if move_distance > self.min_movement:
                # Rate limit movements (max 2 Hz)
                current_time = time.time()
                if current_time - self.last_move_time > 0.5:
                    self.move_robot(new_x, new_y, new_z)
                    self.last_move_time = current_time

    def process_gesture_command(self):
        """
        Process gesture commands and return distance adjustment.
        Returns: "closer", "backup", or None
        """
        if not self.gesture_mode or not self.last_gesture:
            return None

        current_time = time.time()
        if current_time - self.last_gesture_time < self.gesture_cooldown:
            return self.last_gesture.lower()

        return None

    def calculate_new_position(self, offset_x, offset_y, face_size, gesture_command):
        """
        Calculate new robot position based on human position and gestures.

        Uses MONOCULAR VISION (single camera, no depth sensor):
        - Face size in pixels is used as a proxy for distance
        - Larger face = person is closer
        - Smaller face = person is further away
        - Based on similar triangles principle

        Args:
            offset_x: X offset from image center (pixels)
            offset_y: Y offset from image center (pixels)
            face_size: Face width in pixels (proxy for distance)
            gesture_command: "closer", "backup", or None

        Returns:
            (new_x, new_y, new_z) in robot coordinates
        """
        # Start with current position
        new_x = self.current_x
        new_y = self.current_y
        new_z = self.current_z

        # Convert pixel offset to robot movement
        # Approximate: 1 pixel ≈ 0.5mm at current distance
        scale = 0.3  # Conservative scaling factor

        # Move in X-Y to center the human
        new_x += offset_x * scale
        new_y += offset_y * scale

        # Handle gesture commands for distance (Z-axis) - MANUAL CONTROL
        if gesture_command == "closer":
            new_z -= 100.0  # Move 100mm closer
            self.get_logger().info(f'Gesture: Moving closer {self.current_z:.1f} → {new_z:.1f}mm')
            # Disable auto-adjustment temporarily after gesture
            self.auto_distance_adjust = False
        elif gesture_command == "backup":
            new_z += 100.0  # Move 100mm further
            self.get_logger().info(f'Gesture: Backing up {self.current_z:.1f} → {new_z:.1f}mm')
            # Disable auto-adjustment temporarily after gesture
            self.auto_distance_adjust = False
        else:
            # Re-enable auto-adjustment after 5 seconds of no gestures
            if not self.last_gesture or (time.time() - self.last_gesture_time > 5.0):
                self.auto_distance_adjust = True

            # AUTOMATIC DISTANCE ADJUSTMENT using face size (monocular vision)
            if self.auto_distance_adjust and face_size > 0:
                face_size_diff = face_size - self.target_face_size

                # Only adjust if face size is outside tolerance
                if abs(face_size_diff) > self.face_size_tolerance:
                    # Calculate distance adjustment based on face size
                    # If face is too large (too close), move back
                    # If face is too small (too far), move forward
                    # Using proportional control: adjustment proportional to error
                    adjustment = face_size_diff * 0.5  # Scale factor for smooth adjustment

                    # Limit adjustment magnitude per iteration (prevent large jumps)
                    max_adjustment = 50.0  # mm maximum per iteration
                    adjustment = max(-max_adjustment, min(max_adjustment, adjustment))

                    new_z += adjustment

                    if abs(adjustment) > 5.0:  # Only log significant adjustments
                        self.get_logger().info(
                            f'Auto-distance: face {face_size:.0f}px '
                            f'(target {self.target_face_size:.0f}px), '
                            f'adjusting Z by {adjustment:+.1f}mm'
                        )

        # Enforce distance limits
        new_z = max(self.min_distance, min(self.max_distance, new_z))

        # Safety limits for workspace
        new_x = max(0.0, min(500.0, new_x))
        new_y = max(0.0, min(500.0, new_y))

        return new_x, new_y, new_z

    def move_robot(self, x, y, z):
        """
        Send movement command to robot.
        """
        try:
            # Keep orientation pointing forward (camera toward human)
            rx = self.current_rx
            ry = self.current_ry
            rz = self.current_rz

            # Create movement script
            script = f'PTP("CPP",{x:.2f},{y:.2f},{z:.2f},{rx:.2f},{ry:.2f},{rz:.2f},80,150,0,false)'

            self.get_logger().info(f'Moving: ({self.current_x:.1f}, {self.current_y:.1f}, {self.current_z:.1f}) → ({x:.1f}, {y:.1f}, {z:.1f})')

            # Send command
            send_script(script)

            # Update current position
            self.current_x = x
            self.current_y = y
            self.current_z = z

        except Exception as e:
            self.get_logger().error(f'Error moving robot: {str(e)}')


def send_script(script):
    """Send movement command to robot"""
    arm_node = rclpy.create_node('arm')
    arm_cli = arm_node.create_client(SendScript, 'send_script')

    while not arm_cli.wait_for_service(timeout_sec=1.0):
        arm_node.get_logger().info('service not available, waiting again...')

    move_cmd = SendScript.Request()
    move_cmd.script = script
    future = arm_cli.call_async(move_cmd)
    rclpy.spin_until_future_complete(arm_node, future)
    arm_node.destroy_node()


def main(args=None):
    rclpy.init(args=args)

    controller = VloggerController()

    logger = controller.get_logger()
    logger.info('')
    logger.info('==============================================')
    logger.info('  STARTING VLOGGER MODE')
    logger.info('==============================================')
    logger.info('Instructions:')
    logger.info('  - Stay in view of the camera')
    logger.info('  - Robot will keep you centered')
    logger.info('  - Show 1 finger: Move closer')
    logger.info('  - Show 5 fingers: Back up')
    logger.info('==============================================')
    logger.info('')

    # Move to initial vlogger position
    logger.info('Moving to initial position...')
    initial_position = "230.00, 230.00, 800.00, -180.00, 0.0, 0.0"
    script = "PTP(\"CPP\"," + initial_position + ",100,200,0,false)"
    send_script(script)
    time.sleep(2.0)

    logger.info('Ready! Starting tracking...')

    try:
        rclpy.spin(controller)
    except KeyboardInterrupt:
        logger.info('Shutting down...')
    finally:
        controller.destroy_node()
        rclpy.shutdown()
        cv2.destroyAllWindows()


if __name__ == '__main__':
    main()
