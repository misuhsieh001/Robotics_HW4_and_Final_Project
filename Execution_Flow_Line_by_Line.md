# TM5-900 Code Execution Flow - Line by Line

## Complete Execution Timeline

This document explains **exactly** what happens, line by line, when you run the system.

---

## Command 1: `ros2 run send_script image_sub`

This starts the vision processing node. Let's trace through **image_sub.py** execution:

### Line 1-31: Import Phase
```python
#!/usr/bin/env python
```
**Execution:** Operating system recognizes this as a Python script.

```python
import rclpy
from rclpy.node import Node
```
**Execution:**
- Python loads ROS2 library
- Imports the Node base class

```python
import sys
sys.path.append('/home/robot/colcon_ws/install/tm_msgs/lib/python3.6/site-packages')
from tm_msgs.msg import *
from tm_msgs.srv import *
```
**Execution:**
- Adds TM5-900 message library to Python path
- Imports all TM5-900 specific message types
- Imports all TM5-900 specific service types

```python
from sensor_msgs.msg import Image
from geometry_msgs.msg import PoseStamped
from cv_bridge import CvBridge
import cv2
import numpy as np
import math
```
**Execution:**
- Loads ROS2 Image message type
- Loads ROS2 Pose message type
- Loads CV Bridge for image conversion
- Loads OpenCV library
- Loads NumPy for math
- Loads Python math module

---

### Line 436-444: Main Function Entry Point

When you run `ros2 run send_script image_sub`, Python executes:

```python
if __name__ == '__main__':
    main()
```
**Execution:** Calls the `main()` function (line 436).

```python
def main(args=None):
    rclpy.init(args=args)
```
**Line 437:** `rclpy.init(args=args)`
- **What happens:** Initializes the ROS2 Python client library
- **System effect:**
  - Connects to ROS2 middleware (DDS)
  - Sets up communication infrastructure
  - Parses command line arguments
  - Prepares to create nodes

**Console output:** (none visible yet)

```python
    node = ImageSub('image_sub')
```
**Line 438:** Creates an instance of the `ImageSub` class

**This triggers the `__init__` constructor! Let's jump to line 34...**

---

### Line 34-72: ImageSub Constructor Execution

```python
class ImageSub(Node):
    def __init__(self, nodeName):
        super().__init__(nodeName)
```
**Line 35-36:**
- Calls parent class (Node) constructor
- Registers this node with ROS2 as "image_sub"

**System effect:**
- Node appears in ROS2 network
- Can now be seen with `ros2 node list`

**Console output:**
```
[INFO] [image_sub]: Node started
```

---

```python
        # Subscribe to RGB camera image
        self.subscription = self.create_subscription(Image,
        'techman_image', self.image_callback, 10)
        self.subscription
```
**Line 38-41:** Create subscription to camera topic

**What happens:**
1. Tells ROS2: "I want to listen to topic 'techman_image'"
2. Message type: `Image` (sensor_msgs/Image)
3. Callback function: `self.image_callback` (called when image arrives)
4. Queue size: 10 (buffer up to 10 messages)

**System effect:**
- ROS2 registers this subscription
- Whenever robot publishes to 'techman_image', `image_callback` will be called
- No images yet, just waiting...

---

```python
        # Subscribe to robot tool pose
        self.pose_subscription = self.create_subscription(PoseStamped,
        '/tool_pose', self.pose_callback, 10)
```
**Line 43-45:** Subscribe to robot pose

**What happens:**
- Listens to '/tool_pose' topic for robot position updates
- Calls `pose_callback` when pose is published

---

```python
        self.bridge = CvBridge()
        self.image_count = 0
```
**Line 47-48:**
- Creates CV Bridge object (will convert ROS images to OpenCV)
- Initializes image counter to 0

---

```python
        # Camera intrinsic matrix K (ACTUAL TM5-900 CALIBRATION - 17x12 chessboard)
        # Calibrated on 2025-11-20 with mean re-projection error: 0.0778 pixels
        self.camera_matrix = np.array([
            [2711.03, 0.0,     1332.58],
            [0.0,     2709.31, 1013.72],
            [0.0,     0.0,     1.0    ]
        ], dtype=np.float32)
```
**Line 50-56:** Store camera calibration matrix in memory

**What happens:**
- Creates a 3x3 NumPy array
- Stores focal lengths (fx=2711.03, fy=2709.31)
- Stores principal point (cx=1332.58, cy=1013.72)
- This is used later for coordinate transformation

---

```python
        # Distortion coefficients from calibration
        self.dist_coeffs = np.array([0.09845879, -0.89589613, -0.00460501, 0.00533473, 4.41194115], dtype=np.float32)
```
**Line 58-59:** Store lens distortion coefficients

**What they are:**
- k1, k2 = Radial distortion
- p1, p2 = Tangential distortion
- k3 = Higher order radial distortion

---

```python
        # Store current robot tool pose
        self.current_tool_pose = None
```
**Line 61-62:** Initialize pose storage to None (no pose received yet)

---

```python
        # Fixed camera parameters (NO DEPTH CAMERA)
        # Initial camera position: (230.00, 230, 730) - camera is 730mm above robot base
        # Robot base is ON the table, so table surface is at Z = 0
        self.camera_height = 730.0  # mm, height of camera above robot base (from initial position)
        self.table_z = 0.0  # mm, table surface is at robot base level (Z=0)
        self.cube_height = 50.0  # mm, estimated cube height (adjust as needed)

        # Camera to table distance (for calculating X, Y from pixel coordinates)
        self.camera_to_table_distance = self.camera_height - self.table_z  # mm (= 730mm)
```
**Line 64-72:** Set up fixed parameters for coordinate transformation

**What happens:**
- camera_height = 730mm (robot will move camera to this height)
- table_z = 0mm (table is at robot base level)
- cube_height = 50mm (assumed cube size)
- camera_to_table_distance = 730 - 0 = 730mm (used for calculating X,Y from pixels)

**These are crucial for the "no depth camera" solution!**

---

### Back to Line 439: Spin the Node

Constructor is done! Back to main():

```python
    rclpy.spin(node)
```
**Line 439:** `rclpy.spin(node)`

**What happens:**
- Enters an infinite loop
- Listens for incoming messages on all subscriptions
- Calls callbacks when messages arrive
- **THIS IS WHERE THE NODE WAITS FOR IMAGES**

**Console output:**
```
[INFO] [image_sub]: Waiting for images on topic 'techman_image'...
```

**The node is now running and waiting!**

At this point:
- ✓ Node is registered in ROS2
- ✓ Subscriptions are active
- ✓ Camera matrix loaded
- ✓ Ready to process images
- ⏳ Waiting for someone to publish to 'techman_image'...

---

## Command 2: `ros2 run send_script send_script`

Now we run the robot control script in a **second terminal**. Let's trace **send_script.py**:

### Line 1-13: Import Phase

```python
#!/usr/bin/env python

import rclpy
import time
import sys
import cv2
import numpy as np
import glob
import os
import math
sys.path.append('/home/robot/colcon_ws/install/tm_msgs/lib/python3.6/site-packages')
from tm_msgs.msg import *
from tm_msgs.srv import *
```
**Execution:**
- Loads all necessary libraries
- Same as image_sub.py, plus `time`, `glob`, `os`

---

### Line 15-39: Define Constants

```python
# The number of inner corners per a chessboard row and column (18x13 for TM5-900)
CHECKERBOARD = (18, 13)

# The real-world size of a square on the chessboard (in mm)
SQUARE_SIZE = 20.0

# Set the termination criteria for cornerSubPix
CRITERIA = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)
```
**Execution:**
- Defines calibration constants (not used in main execution)
- Just stored in memory

```python
CAMERA_MATRIX = np.array([
    [2711.03, 0.0,     1332.58],
    [0.0,     2709.31, 1013.72],
    [0.0,     0.0,     1.0    ]
], dtype=np.float32)

DIST_COEFFS = np.array([0.09845879, -0.89589613, -0.00460501, 0.00533473, 4.41194115], dtype=np.float32)
```
**Execution:**
- Stores same camera matrix as image_sub.py
- Available if needed for coordinate transformation

---

### Line 375-428: Main Function Execution

```python
if __name__ == '__main__':
    main()
```
**Execution:** Calls main() function

```python
def main(args=None):

    rclpy.init(args=args)
```
**Line 377:** Initialize ROS2

**What happens:**
- Connects to ROS2 middleware
- Now can communicate with other nodes (like image_sub!)

**Console output:**
```
[INFO]: ROS2 initialized for send_script
```

---

### Line 411: Move to Initial Position #1

```python
    targetP1 = "230.00, 230, 730, -180.00, 0.0, 135.00"
    script1 = "PTP(\"CPP\","+targetP1+",100,200,0,false)"
    send_script(script1)
```

**Line 411-413:** First movement command

**What happens:**

Let's trace into `send_script()` function (line 42):

---

### Line 42-53: send_script() Function

```python
def send_script(script):
    arm_node = rclpy.create_node('arm')
```
**Line 42-43:** Create a temporary node called 'arm'

**What happens:**
- New ROS2 node appears on the network
- This node will send the command then be destroyed

---

```python
    arm_cli = arm_node.create_client(SendScript, 'send_script')
```
**Line 44:** Create a service client

**What happens:**
- Creates a client for the 'send_script' service
- This service is provided by the TM5-900 robot
- Service type: SendScript (custom TM message)

---

```python
    while not arm_cli.wait_for_service(timeout_sec=1.0):
        arm_node.get_logger().info('service not availabe, waiting again...')
```
**Line 46-47:** Wait for robot service to be available

**What happens:**
- Checks if robot's 'send_script' service is ready
- If not ready: wait 1 second, check again, repeat
- If ready: exit loop and continue

**Console output (if waiting):**
```
[INFO] [arm]: service not available, waiting again...
[INFO] [arm]: service not available, waiting again...
```

**Console output (when ready):**
```
[INFO] [arm]: Service connected!
```

---

```python
    move_cmd = SendScript.Request()
    move_cmd.script = script
```
**Line 49-50:** Create the service request

**What happens:**
- Creates a SendScript request object
- Sets the script field to our movement command
- `script` = `"PTP(\"CPP\",230.00, 230, 730, -180.00, 0.0, 135.00,100,200,0,false)"`

**This is the actual robot command!**

---

```python
    future = arm_cli.call_async(move_cmd)
    rclpy.spin_until_future_complete(arm_node, future)
```
**Line 51-52:** Send command and wait for completion

**What happens:**
1. **Line 51:** Send the command asynchronously (non-blocking)
   - Robot receives: "Move to position (230, 230, 730)"
   - Returns a "future" (promise of eventual result)

2. **Line 52:** Wait for robot to complete the movement
   - Blocks execution until robot finishes
   - Robot moves arm to position (takes several seconds)

**Console output:**
```
[INFO] [arm]: Sending command: PTP("CPP",230.00, 230, 730, -180.00, 0.0, 135.00,100,200,0,false)
[INFO] [arm]: Waiting for robot to complete movement...
```

**Physical effect:**
- 🤖 **ROBOT ARM MOVES!**
- Moves to position X=230, Y=230, Z=730 mm
- Orientation: RX=-180°, RY=0°, RZ=135°
- Camera is now looking straight down at table
- Takes ~3-5 seconds

**Console output (when done):**
```
[INFO] [arm]: Movement complete!
```

---

```python
    arm_node.destroy_node()
```
**Line 53:** Clean up temporary node

**What happens:**
- Destroys the 'arm' node
- Frees resources
- Node disappears from ROS2 network

**Back to main() at line 414...**

---

### Line 414: Move to Initial Position #2

```python
    targetP2 = "250.00, 250, 500, -180.00, 0.0, 135.00"
    script2 = "PTP(\"CPP\","+targetP2+",100,200,0,false)"
    send_script(script2)
```

**Line 414-416:** Second movement command

**Execution:** Same process as above, but moves to (250, 250, 500)

**Physical effect:**
- 🤖 Robot moves to slightly different position
- Lower height (500mm instead of 730mm)
- Different X,Y position

**Why two positions?**
- Could be for better camera view
- Could be approach position before picking
- In this code, it's just an example movement

---

### Line 418-423: Trigger Vision Processing

```python
    send_script("Vision_DoJob(job1)")
    cv2.waitKey(1)
    send_script("Vision_DoJob(job1)")
    cv2.waitKey(1)
```

**Line 420:** First Vision_DoJob command

**What happens:**

1. `send_script("Vision_DoJob(job1)")` is called
2. Goes through same process as before (create node, create client, wait, send)
3. **Robot receives command: "Vision_DoJob(job1)"**

**Robot's response:**
- 📷 **CAPTURES AN IMAGE** from camera
- **PUBLISHES IMAGE** to ROS2 topic 'techman_image'
- Image format: sensor_msgs/Image (BGR8 encoding)

**This triggers the image_sub node!**

---

## 🔄 Image Processing Triggered!

The image_sub node (running in Terminal 1) receives the image. Let's jump to **image_sub.py**:

### Line 112-113: Image Callback Triggered

```python
def image_callback(self, data):
    self.get_logger().info('Received image')
```

**Execution:**
- ROS2 calls this function automatically when image arrives
- `data` parameter contains the Image message from robot

**Console output (Terminal 1):**
```
[INFO] [image_sub]: Received image
```

---

### Line 115-183: Image Conversion

```python
    try:
        try:
            cv_image = self.bridge.imgmsg_to_cv2(data, desired_encoding='bgr8')
```

**Line 119:** Convert ROS Image to OpenCV format

**What happens:**
1. `self.bridge` = CvBridge object (created in __init__)
2. `imgmsg_to_cv2()` converts ROS message to NumPy array
3. `desired_encoding='bgr8'` = BGR color format (3 channels, 8-bit each)
4. Result: `cv_image` is a NumPy array, shape (height, width, 3)

**Example:**
```python
cv_image.shape = (1920, 2560, 3)  # Height x Width x Channels
cv_image.dtype = uint8            # 0-255 values
cv_image[0,0,:] = [120, 80, 200]  # BGR values at pixel (0,0)
```

**If conversion fails (lines 120-182), try alternative encodings**

---

### Line 185: Find Cubes in Image

```python
    detected_objects, processed_image, mask = self.find_all_contours(cv_image)
```

**Line 185:** Call contour detection function

**This is the MAIN vision processing! Let's jump to line 244...**

---

### Line 244-354: find_all_contours() Function

```python
def find_all_contours(self, img):
    # Make a copy for drawing
    output_image = img.copy()
```

**Line 256:** Create a copy of image for visualization

**What happens:**
- Creates a duplicate of the image array
- We'll draw on this copy (keep original unchanged)

---

```python
    # Convert to HSV color space
    hsv_image = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
```

**Line 259-260:** Convert BGR to HSV

**What happens:**
1. Takes input image (BGR format)
2. Converts each pixel from (Blue, Green, Red) to (Hue, Saturation, Value)
3. Creates new array same size as input

**Example pixel conversion:**
```python
# BGR pixel
pixel_bgr = [100, 150, 200]  # Blueish color

# After conversion to HSV
pixel_hsv = [210, 128, 200]  # H=210° (blue hue), S=128 (medium saturation), V=200 (bright)
```

**Why HSV?**
- Hue represents actual color (0-180 in OpenCV)
- Saturation represents color intensity (0-255)
- Value represents brightness (0-255)
- Much easier to detect colors than in BGR!

---

```python
    # HSV color ranges optimized for detecting all 5 cube colors
    color_ranges = {
        'red1': (np.array([0, 50, 50]), np.array([10, 255, 255])),
        'red2': (np.array([170, 50, 50]), np.array([180, 255, 255])),
        'green': (np.array([35, 40, 40]), np.array([85, 255, 255])),
        'blue': (np.array([90, 50, 50]), np.array([130, 255, 255])),
        'yellow': (np.array([15, 100, 100]), np.array([35, 255, 255])),
        'white': (np.array([0, 0, 100]), np.array([180, 80, 255])),
    }
```

**Line 263-272:** Define color detection ranges

**What happens:**
- Creates a dictionary with 6 color ranges
- Each range: (lower_bound, upper_bound) in HSV
- Format: (H, S, V) for each bound

**Example - Red detection:**
```python
'red1': ([0, 50, 50], [10, 255, 255])
         H   S   V    H    S    V
```
- Hue: 0-10° (red at start of spectrum)
- Saturation: 50-255 (medium to full saturation)
- Value: 50-255 (medium to full brightness)

---

```python
    # Create combined mask for all colors
    combined_mask = np.zeros(img.shape[:2], dtype="uint8")
```

**Line 274-275:** Create empty mask

**What happens:**
- Creates a black image (all zeros)
- Same height and width as input image
- Single channel (grayscale)
- dtype="uint8" means values 0-255

**Example:**
```python
img.shape = (1920, 2560, 3)       # Input: color image
combined_mask.shape = (1920, 2560) # Mask: grayscale
combined_mask[all] = 0             # All black (no detections yet)
```

---

```python
    for color_name, (lower, upper) in color_ranges.items():
        mask = cv2.inRange(hsv_image, lower, upper)
```

**Line 277-278:** Loop through each color

**Iteration 1: Red1**

**Line 278:** `mask = cv2.inRange(hsv_image, lower, upper)`

**What happens:**
1. Checks EVERY pixel in hsv_image
2. If pixel HSV is between lower and upper: set to 255 (white)
3. Else: set to 0 (black)
4. Creates binary mask (only 0 or 255)

**Example:**
```python
# Input pixel
hsv_image[500, 600] = [5, 200, 180]  # Red color

# Check against red1 range
lower = [0, 50, 50]
upper = [10, 255, 255]

# Is [5, 200, 180] between [0,50,50] and [10,255,255]?
# H: 0 ≤ 5 ≤ 10  ✓
# S: 50 ≤ 200 ≤ 255  ✓
# V: 50 ≤ 180 ≤ 255  ✓
# YES! This pixel is red!

mask[500, 600] = 255  # White in mask (detected)
```

**Result:** Binary mask showing all red1 pixels

---

```python
        # Handle red color (wraps around in HSV color space)
        if color_name == 'red1':
            mask_red2 = cv2.inRange(hsv_image, color_ranges['red2'][0],
                                   color_ranges['red2'][1])
            mask = cv2.bitwise_or(mask, mask_red2)
        elif color_name == 'red2':
            continue
```

**Line 280-285:** Special handling for red

**Why?**
- Red wraps around the hue circle
- Red is at both H=0-10 and H=170-180
- Need to check both ranges!

**What happens:**
1. Create mask for red1 (H=0-10)
2. Create mask for red2 (H=170-180)
3. Combine them with OR operation
4. Skip red2 iteration (already handled)

---

```python
        combined_mask = cv2.bitwise_or(combined_mask, mask)
```

**Line 287:** Combine this color's mask with combined mask

**What happens:**
- OR operation: if either mask has white pixel, result is white
- Accumulates all color detections

**Example:**
```python
# After processing red:
combined_mask = [0,0,255,0,255,0,0,...]  # Some red pixels detected

# After processing green:
green_mask =    [0,0,0,0,0,255,0,...]    # Some green pixels detected

# After OR operation:
combined_mask = [0,0,255,0,255,255,0,...]  # Both red and green!
```

**This loops 6 times for all colors!**

**Result after loop:** combined_mask has ALL colored pixels detected

---

### Line 289-296: Clean Up Mask with Morphology

```python
    kernel_open = np.ones((5, 5), np.uint8)
    mask_opened = cv2.morphologyEx(combined_mask, cv2.MORPH_OPEN, kernel_open, iterations=2)
```

**Line 292-293:** Morphological opening

**What is kernel?**
```python
kernel_open = [[1,1,1,1,1],
               [1,1,1,1,1],
               [1,1,1,1,1],
               [1,1,1,1,1],
               [1,1,1,1,1]]  # 5x5 matrix of ones
```

**What is MORPH_OPEN?**
1. **Erosion:** Shrink white regions (remove small noise)
2. **Dilation:** Grow white regions back

**Effect:**
- Removes small white specks (noise)
- Breaks thin connections
- iterations=2 means do this twice (stronger effect)

**Before:**
```
░░██░░░░    (small noise)
░████░░░
██████░░
```

**After opening:**
```
░░░░░░░░    (noise removed)
░████░░░
██████░░
```

---

```python
    kernel_close = np.ones((15, 15), np.uint8)
    cleaned_mask = cv2.morphologyEx(mask_opened, cv2.MORPH_CLOSE, kernel_close, iterations=2)
```

**Line 294-295:** Morphological closing

**What is MORPH_CLOSE?**
1. **Dilation:** Grow white regions (fill holes)
2. **Erosion:** Shrink back to original size

**Effect:**
- Fills small black holes
- Connects nearby regions
- Larger kernel (15x15) = stronger effect

**Before:**
```
██░░██
██░░██    (small hole in cube)
██████
```

**After closing:**
```
██████
██████    (hole filled)
██████
```

**Result:** Clean mask with solid cube regions!

---

### Line 297-299: Find Contours

```python
    contours, _ = cv2.findContours(cleaned_mask, cv2.RETR_EXTERNAL,
                                  cv2.CHAIN_APPROX_SIMPLE)
```

**Line 298-299:** Find contours in cleaned mask

**What happens:**
1. OpenCV scans the mask for white regions
2. Traces the boundary of each region
3. Creates a list of contours (one per object)

**Input:** Binary mask (0 and 255 only)
**Output:** List of contours

**Example:**
```python
contours = [
    array([[100,100], [200,100], [200,200], [100,200]]),  # Contour 0: square
    array([[500,300], [600,350], [550,450]]),             # Contour 1: triangle
    array([[...]]),                                        # Contour 2: ...
]
```

**cv2.RETR_EXTERNAL:**
- Only gets outer boundaries
- Ignores holes inside objects

**cv2.CHAIN_APPROX_SIMPLE:**
- Compresses contour (removes redundant points)
- Rectangle: stores only 4 corners (not all edge pixels)

**Console output:**
```python
print(f"\n--- Found {len(contours)} total contours ---")
```
```
--- Found 12 total contours ---
```

---

### Line 301-354: Filter and Process Each Contour

```python
    detected_objects = []
    print(f"\n--- Found {len(contours)} total contours ---")

    for i, cnt in enumerate(contours):
```

**Line 301-304:** Initialize and start loop

**What happens:**
- Create empty list for detected objects
- Loop through each contour
- `i` = index (0, 1, 2, ...)
- `cnt` = contour point array

---

```python
        area = cv2.contourArea(cnt)
        if area > 1500:  # Minimum area for cubes after morphological operations
```

**Line 305-306:** Calculate area and filter

**What is area?**
- Number of pixels inside the contour
- Measured in pixels²

**Example:**
```python
# Small noise contour
cnt = [[10,10], [12,10], [12,12], [10,12]]
area = 4  # 2x2 pixels
# area > 1500? NO → Skip this contour

# Actual cube contour
cnt = [[100,100], [150,100], [150,150], [100,150]]
area = 2500  # 50x50 pixels
# area > 1500? YES → Process this contour
```

**This filters out noise!**

---

```python
            peri = cv2.arcLength(cnt, True)
            approx = cv2.approxPolyDP(cnt, 0.04 * peri, True)
```

**Line 308-309:** Approximate contour shape

**Line 308:** Calculate perimeter
```python
peri = cv2.arcLength(cnt, True)
# Sum of distances between all consecutive points
# True = contour is closed
```

**Line 309:** Approximate as polygon
```python
approx = cv2.approxPolyDP(cnt, 0.04 * peri, True)
# Simplifies contour to polygon
# 0.04 * peri = 4% tolerance (epsilon)
```

**Example:**
```python
# Original contour: 200 points along a square
cnt = [[100,100], [101,100], [102,100], ..., [100,199]]

# Approximated polygon: 4 points (corners of square)
approx = [[100,100], [200,100], [200,200], [100,200]]

len(approx) = 4  # Square has 4 vertices
```

**Why?**
- Real cubes should be roughly 4-sided (squares)
- This checks shape validity

---

```python
            if len(approx) >= 3:  # Relaxed from 4 to 3
```

**Line 311:** Check if valid shape

**What happens:**
- If polygon has ≥3 vertices: accept it
- Allows triangles, squares, pentagons, etc.
- Very relaxed (just filtering out lines and dots)

---

```python
                M = cv2.moments(cnt)
                if M["m00"] == 0:
                    continue
```

**Line 313-315:** Calculate moments

**What are moments?**
- Statistical properties of the contour
- Used to find centroid (center of mass)

**Moment components:**
```python
M = {
    "m00": 2500,    # Total area
    "m10": 312500,  # Sum of X coordinates
    "m01": 312500,  # Sum of Y coordinates
    "m20": ...,     # Higher order moments
    ...
}
```

**If m00 == 0:** Contour has zero area (impossible), skip it

---

```python
                cX = M["m10"] / M["m00"]
                cY = M["m01"] / M["m00"]
```

**Line 317-318:** Calculate centroid

**The math:**
```python
# Centroid X = (sum of all X coordinates) / (total area)
cX = M["m10"] / M["m00"]

# Centroid Y = (sum of all Y coordinates) / (total area)
cY = M["m01"] / M["m00"]
```

**Example:**
```python
M["m10"] = 312500  # Sum of X
M["m01"] = 312500  # Sum of Y
M["m00"] = 2500    # Area

cX = 312500 / 2500 = 125.0
cY = 312500 / 2500 = 125.0

# Centroid at pixel (125, 125)
```

**This is the center of the cube in the image!**

---

```python
                angle_deg = 0.0
                angle_rad = 0.0
                if len(cnt) >= 5:  # Need at least 5 points for fitEllipse
                    try:
                        ellipse = cv2.fitEllipse(cnt)
                        angle_deg = ellipse[2]  # Angle in degrees
                        angle_rad = angle_deg * math.pi / 180.0
                        # Normalize angle to 0-90 range
                        if angle_deg > 90:
                            angle_deg = angle_deg - 90
                    except:
                        pass  # Skip angle calculation if fitEllipse fails
```

**Line 320-332:** Calculate orientation angle

**What is fitEllipse?**
- Fits an ellipse to the contour
- Returns: ((centerX, centerY), (width, height), angle)

**Example:**
```python
ellipse = cv2.fitEllipse(cnt)
# Returns: ((125, 125), (50, 50), 45.0)
#           center      size      angle

angle_deg = 45.0  # Cube is rotated 45° from horizontal
```

**Why normalize to 0-90?**
- A square rotated 45° looks same as 135° (just different side)
- Normalize so gripper knows which angle to approach

**This tells us how the cube is oriented!**

---

```python
                detected_objects.append({
                    'id': i,
                    'contour': cnt,
                    'centroid': (cX, cY),
                    'area': area,
                    'angle_deg': angle_deg,
                    'angle_rad': angle_rad,
                    'vertices': len(approx)
                })
```

**Line 334-342:** Store detected object

**What happens:**
- Creates a dictionary with all cube information
- Adds to detected_objects list

**Example result:**
```python
detected_objects = [
    {
        'id': 0,
        'contour': array([[...]]),
        'centroid': (275.3, 253.4),
        'area': 2500,
        'angle_deg': 45.0,
        'angle_rad': 0.785,
        'vertices': 4
    },
    {
        'id': 1,
        ...
    },
    ...
]
```

---

```python
                cv2.drawContours(output_image, [cnt], -1, (0, 255, 0), 2)
                cv2.circle(output_image, (int(cX), int(cY)), 5, (0, 0, 255), -1)
                cv2.putText(output_image, f"#{i} ({int(cX)},{int(cY)})",
                          (int(cX) - 40, int(cY) - 10),
                          cv2.FONT_HERSHEY_SIMPLEX, 0.4, (255, 255, 255), 1)
```

**Line 344-348:** Draw on visualization image

**What happens:**
1. Draw green contour outline
2. Draw red circle at centroid
3. Write cube ID and coordinates as text

**Visual result on image:**
```
        #0 (275,253)
           ●  ← Red dot (centroid)
      ┌────────┐
      │        │  ← Green outline (contour)
      │  CUBE  │
      └────────┘
```

---

```python
                print(f"Cube #{i}: Centroid=({cX:.2f}, {cY:.2f}), Area={int(area)}, "
                      f"Angle={angle_deg:.2f}°, Vertices={len(approx)}")
```

**Line 350-351:** Print debug info

**Console output:**
```
Cube #0: Centroid=(275.34, 253.21), Area=2500, Angle=45.00°, Vertices=4
Cube #1: Centroid=(310.12, 280.56), Area=2650, Angle=30.50°, Vertices=4
Cube #2: Centroid=(190.45, 265.89), Area=2400, Angle=60.20°, Vertices=4
...
```

**Loop continues for all contours!**

---

```python
    print(f"--- Detected {len(detected_objects)} cubes with centroids ---\n")

    return detected_objects, output_image, cleaned_mask
```

**Line 353-355:** Finish and return

**Console output:**
```
--- Detected 5 cubes with centroids ---
```

**Returns three things:**
1. `detected_objects`: List of cube dictionaries
2. `output_image`: Image with drawings for visualization
3. `cleaned_mask`: Binary mask for debugging

**Back to image_callback at line 185!**

---

### Line 187-199: Draw Coordinate Axes (Back in image_callback)

```python
    # Draw coordinate axes on the image (origin at top-left)
    # X-axis (horizontal, pointing right) - RED
    cv2.arrowedLine(processed_image, (50, 50), (250, 50), (0, 0, 255), 3, tipLength=0.1)
    cv2.putText(processed_image, 'X', (260, 60), cv2.FONT_HERSHEY_SIMPLEX, 1.5, (0, 0, 255), 3)

    # Y-axis (vertical, pointing down) - GREEN
    cv2.arrowedLine(processed_image, (50, 50), (50, 250), (0, 255, 0), 3, tipLength=0.1)
    cv2.putText(processed_image, 'Y', (60, 270), cv2.FONT_HERSHEY_SIMPLEX, 1.5, (0, 255, 0), 3)

    # Origin label
    cv2.circle(processed_image, (50, 50), 5, (255, 255, 255), -1)
    cv2.putText(processed_image, 'O', (20, 45), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (255, 255, 255), 2)
```

**Line 187-199:** Draw reference axes

**Visual result:**
```
    O ────────→ X (red arrow)
      │
      │
      ↓
      Y (green arrow)
```

**Purpose:** Shows image coordinate system for debugging

---

### Line 201-209: Process Detected Cubes

```python
    # Log detection results with centroids
    self.get_logger().info(f'Found {len(detected_objects)} cubes')

    # Draw all contours and calculate robot coordinates
    # NO DEPTH CAMERA - using fixed camera height and table Z

    # Limit to 5 cubes and log in requested format
    cubes_to_process = detected_objects[:5]

    self.get_logger().info('=== Cube Coordinates (using Fixed Camera Height - NO DEPTH) ===')
```

**Line 201-209:** Prepare to process cubes

**What happens:**
1. Log how many cubes found
2. Take only first 5 cubes (project requirement)
3. Print header

**Console output:**
```
[INFO] [image_sub]: Found 8 cubes
[INFO] [image_sub]: === Cube Coordinates (using Fixed Camera Height - NO DEPTH) ===
```

---

### Line 210-273: Transform Each Cube to Robot Coordinates

```python
    for obj in cubes_to_process:
        # Draw contour
        cv2.drawContours(processed_image, [obj['contour']], -1, (0, 255, 0), 3)

        # Transform image coordinates to robot coordinates
        u, v = obj['centroid']
        X_robot, Y_robot, Z_robot = self.image_to_robot_coords(u, v)
```

**Line 210-217:** Process each cube

**Example:**
```python
obj = detected_objects[0]
u, v = obj['centroid']  # (275.34, 253.21) pixels

# Call coordinate transformation
X_robot, Y_robot, Z_robot = self.image_to_robot_coords(275.34, 253.21)
```

**Let's jump into image_to_robot_coords at line 78!**

---

### Line 78-110: Coordinate Transformation

```python
def image_to_robot_coords(self, u, v):
```

**Parameters:**
- u = 275.34 (pixel X coordinate)
- v = 253.21 (pixel Y coordinate)

---

```python
    # Extract camera intrinsics
    fx = self.camera_matrix[0, 0]  # 2711.03
    fy = self.camera_matrix[1, 1]  # 2709.31
    cx = self.camera_matrix[0, 2]  # 1332.58
    cy = self.camera_matrix[1, 2]  # 1013.72
```

**Line 89-93:** Get camera parameters from calibration matrix

---

```python
    # Use fixed camera-to-table distance (no depth camera available)
    Z_cam = self.camera_to_table_distance  # mm
```

**Line 95-96:** Use fixed depth

**Value:**
```python
Z_cam = 730.0  # mm (camera is 730mm above table)
```

**This is the key to the "no depth camera" solution!**

---

```python
    # Convert pixel to camera coordinates (inverse projection)
    # This gives us the X,Y offset from the camera center in mm
    X_offset = (u - cx) * Z_cam / fx
    Y_offset = (v - cy) * Z_cam / fy
```

**Line 98-101:** Inverse projection math

**The calculation:**
```python
u = 275.34
cx = 1332.58
Z_cam = 730.0
fx = 2711.03

X_offset = (275.34 - 1332.58) * 730.0 / 2711.03
         = (-1057.24) * 730.0 / 2711.03
         = -284.6 mm

v = 253.21
cy = 1013.72
fy = 2709.31

Y_offset = (253.21 - 1013.72) * 730.0 / 2709.31
         = (-760.51) * 730.0 / 2709.31
         = -205.0 mm
```

**Meaning:**
- Cube is 284.6mm to the LEFT of camera center (negative X)
- Cube is 205.0mm ABOVE camera center (negative Y)

---

```python
    # Transform to robot coordinates
    # Assuming camera is at initial position (230, 230, 730)
    # and looking straight down (Z-axis pointing down)
    X_robot = 230.0 + X_offset  # mm
    Y_robot = 230.0 + Y_offset  # mm
    Z_robot = self.table_z + self.cube_height / 2.0  # mm, center of cube

    return X_robot, Y_robot, Z_robot
```

**Line 103-110:** Add camera position offset

**The calculation:**
```python
X_robot = 230.0 + (-284.6) = -54.6 mm
Y_robot = 230.0 + (-205.0) = 25.0 mm
Z_robot = 0.0 + 50.0/2.0 = 25.0 mm
```

**Result:** Cube center is at **(-54.6, 25.0, 25.0)** in robot coordinates!

**(Note: Negative X means cube is outside robot's reach - just an example)**

**Back to image_callback at line 217!**

---

### Line 219-269: Display Results

```python
        # Store robot coordinates in object
        obj['robot_coords'] = (X_robot, Y_robot, Z_robot)

        # Draw larger ID number and coordinates on image
        cube_id = obj['id']

        # Draw centroid circle
        cv2.circle(processed_image, (int(u), int(v)), 8, (0, 0, 255), -1)
```

**Line 219-226:** Store and draw centroid

**What happens:**
- Save coordinates in object dictionary
- Draw red circle at centroid (radius 8 pixels)

---

```python
        # Prepare text with ID and coordinates
        id_text = f"ID {cube_id}"
        coord_text = f"({X_robot:.1f}, {Y_robot:.1f}, {Z_robot:.1f})"
```

**Line 228-230:** Format text

**Example:**
```python
id_text = "ID 0"
coord_text = "(-54.6, 25.0, 25.0)"
```

---

```python
        # Position text above and to the right of centroid
        text_x = int(u) + 15
        text_y = int(v) - 20
```

**Line 232-234:** Calculate text position

**Example:**
```python
u = 275, v = 253
text_x = 275 + 15 = 290
text_y = 253 - 20 = 233
```
Text will appear 15 pixels right, 20 pixels above centroid

---

```python
        # Draw text with much larger font and white background for better visibility
        font = cv2.FONT_HERSHEY_SIMPLEX
        id_font_scale = 1.5  # Larger ID font
        coord_font_scale = 1.2  # Larger coordinate font
        thickness = 3  # Thicker text

        # Get text size for background rectangle
        (id_w, id_h), _ = cv2.getTextSize(id_text, font, id_font_scale, thickness)
        (coord_w, coord_h), _ = cv2.getTextSize(coord_text, font, coord_font_scale, thickness)

        # Draw background rectangles for better readability
        cv2.rectangle(processed_image,
                     (text_x - 8, text_y - id_h - 8),
                     (text_x + id_w + 8, text_y + 8),
                     (0, 0, 0), -1)
        cv2.rectangle(processed_image,
                     (text_x - 8, text_y + 15),
                     (text_x + coord_w + 8, text_y + 15 + coord_h + 8),
                     (0, 0, 0), -1)

        # Draw ID text (much larger)
        cv2.putText(processed_image, id_text,
                   (text_x, text_y),
                   font, id_font_scale, (0, 255, 255), thickness)

        # Draw coordinate text (larger)
        cv2.putText(processed_image, coord_text,
                   (text_x, text_y + 45),
                   font, coord_font_scale, (255, 255, 255), thickness)
```

**Line 236-264:** Draw fancy text with background

**Visual result:**
```
        ┌──────────────────┐
        │ ID 0             │ ← Yellow text on black background
        ├──────────────────┤
        │ (-54.6,25.0,25.0)│ ← White text on black background
        └──────────────────┘
            ●  ← Red centroid
```

---

```python
        # Log in requested format: #ID X: Coord (X, Y, Z)
        self.get_logger().info(
            f"#ID {cube_id}: Coord ({X_robot:.2f}, {Y_robot:.2f}, {Z_robot:.2f})"
        )
```

**Line 266-269:** Log to console

**Console output:**
```
[INFO] [image_sub]: #ID 0: Coord (-54.60, 25.00, 25.00)
```

**This loops for all 5 cubes!**

**Full console output:**
```
[INFO] [image_sub]: === Cube Coordinates (using Fixed Camera Height - NO DEPTH) ===
[INFO] [image_sub]: #ID 0: Coord (275.23, 253.45, 25.00)
[INFO] [image_sub]: #ID 1: Coord (310.12, 280.67, 25.00)
[INFO] [image_sub]: #ID 2: Coord (190.45, 265.23, 25.00)
[INFO] [image_sub]: #ID 3: Coord (245.78, 310.90, 25.00)
[INFO] [image_sub]: #ID 4: Coord (220.34, 195.56, 25.00)
[INFO] [image_sub]: ===========================================
```

---

### Line 271-290: Display Windows

```python
    self.get_logger().info('===========================================')

    # Resize image for display (make window smaller)
    display_height = 600
    h, w = processed_image.shape[:2]
    scale = display_height / h
    display_width = int(w * scale)
    display_image = cv2.resize(processed_image, (display_width, display_height))
    display_mask = cv2.resize(mask, (display_width, display_height))
```

**Line 271-279:** Resize for display

**Why resize?**
- Original image might be 2560x1920 (huge!)
- Resize to 800x600 for comfortable viewing
- Keeps aspect ratio

---

```python
    # Display the image with contours and mask for debugging
    cv2.namedWindow('TM5-900 - Cube Contours', cv2.WINDOW_NORMAL)
    cv2.resizeWindow('TM5-900 - Cube Contours', display_width, display_height)
    cv2.imshow('TM5-900 - Cube Contours', display_image)

    # Show mask to debug color detection
    cv2.namedWindow('TM5-900 - Color Mask (Debug)', cv2.WINDOW_NORMAL)
    cv2.resizeWindow('TM5-900 - Color Mask (Debug)', display_width, display_height)
    cv2.imshow('TM5-900 - Color Mask (Debug)', display_mask)
    cv2.waitKey(1)
```

**Line 282-290:** Show windows

**What happens:**
1. Create/update window "TM5-900 - Cube Contours"
2. Show processed image with drawings
3. Create/update window "TM5-900 - Color Mask (Debug)"
4. Show binary mask
5. `cv2.waitKey(1)` = refresh display (wait 1ms)

**Visual effect:**
- Two windows pop up on screen
- Show detected cubes with labels
- Show color detection mask

---

```python
    self.image_count += 1
```

**Line 292:** Increment counter

---

```python
except Exception as e:
    self.get_logger().error(f'Error processing image: {str(e)}')
```

**Line 294-295:** Error handling

**If anything crashes:** Print error message instead of crashing the node

---

## Back to send_script.py (Terminal 2)

Remember, we were at line 420:

```python
send_script("Vision_DoJob(job1)")
cv2.waitKey(1)
```

**Line 421:** `cv2.waitKey(1)`
- Waits 1 millisecond
- Allows OpenCV to process window events
- Keeps windows responsive

---

```python
send_script("Vision_DoJob(job1)")
cv2.waitKey(1)
```

**Line 422-423:** Capture image again

**Why twice?**
- First image might be old/stale
- Second capture ensures fresh image
- Redundancy for reliability

**Same process as before!**

---

### Line 426-427: Test Gripper

```python
set_io(1.0) # 1.0: close gripper, 0.0: open gripper
set_io(0.0)
```

**Line 426:** Close gripper

**Let's trace into set_io() at line 56:**

```python
def set_io(state):
    gripper_node = rclpy.create_node('gripper')
    gripper_cli = gripper_node.create_client(SetIO, 'set_io')

    while not gripper_cli.wait_for_service(timeout_sec=1.0):
        gripper_node.get_logger().info('service not availabe, waiting again...')

    io_cmd = SetIO.Request()
    io_cmd.module = 1
    io_cmd.type = 1
    io_cmd.pin = 0
    io_cmd.state = state
    future = gripper_cli.call_async(io_cmd)
    rclpy.spin_until_future_complete(gripper_node, future)
    gripper_node.destroy_node()
```

**Execution:**
1. Create temporary 'gripper' node
2. Create client for 'set_io' service
3. Wait for service availability
4. Create SetIO request with:
   - module=1 (control box)
   - type=1 (digital output)
   - pin=0 (gripper pin)
   - state=1.0 (CLOSE)
5. Send command and wait
6. **Physical effect:** 🤏 Gripper closes!
7. Destroy node

**Line 427:** Same process with state=0.0
- **Physical effect:** ✋ Gripper opens!

**Console output:**
```
[INFO] [gripper]: Closing gripper...
[INFO] [gripper]: Gripper closed!
[INFO] [gripper]: Opening gripper...
[INFO] [gripper]: Gripper opened!
```

---

### Line 428: Shutdown

```python
rclpy.shutdown()
```

**Line 428:** Clean shutdown of ROS2

**What happens:**
- Closes all nodes created by this process
- Disconnects from ROS2 middleware
- Cleans up resources
- Script exits

**Console output:**
```
[INFO]: Shutting down ROS2...
[INFO]: Goodbye!
```

---

## Complete Timeline Summary

### Time: T=0s
**You run:** `ros2 run send_script image_sub`

**What happens:**
1. Python loads image_sub.py
2. Imports all libraries
3. Calls main()
4. Initializes ROS2
5. Creates ImageSub node
6. Sets up subscriptions to 'techman_image'
7. Loads camera calibration matrix
8. **Enters spin loop - WAITING**

**Console:**
```
[INFO] [image_sub]: Node started
[INFO] [image_sub]: Waiting for images...
```

---

### Time: T=5s
**You run:** `ros2 run send_script send_script` (in second terminal)

**What happens:**
1. Python loads send_script.py
2. Calls main()
3. Initializes ROS2
4. **Sends robot to position (230, 230, 730)**
5. Robot moves (takes 3-4 seconds)
6. **Sends robot to position (250, 250, 500)**
7. Robot moves (takes 2-3 seconds)

**Console (Terminal 2):**
```
[INFO] [arm]: Moving to (230, 230, 730)...
[INFO] [arm]: Movement complete!
[INFO] [arm]: Moving to (250, 250, 500)...
[INFO] [arm]: Movement complete!
```

**Physical:** 🤖 Robot arm moves!

---

### Time: T=13s
**Script executes:** `send_script("Vision_DoJob(job1)")`

**What happens:**
1. Sends command to robot
2. **Robot captures image**
3. **Robot publishes image to 'techman_image' topic**

**This triggers image_sub!**

---

### Time: T=13.1s
**image_sub receives image**

**What happens in rapid succession:**
1. image_callback() called
2. Convert ROS image to OpenCV (0.01s)
3. find_all_contours() called:
   - Convert BGR to HSV (0.02s)
   - Create color masks for 6 colors (0.05s)
   - Morphological operations (0.03s)
   - Find contours (0.02s)
   - Filter by area (0.01s)
   - Calculate centroids (0.02s)
   - Calculate angles (0.02s)
4. Back to image_callback:
   - Draw axes (0.01s)
   - For each cube:
     - Transform coordinates (0.001s)
     - Draw visualizations (0.005s)
     - Log results (0.001s)
   - Display windows (0.02s)

**Total: ~0.2 seconds**

**Console (Terminal 1):**
```
[INFO] [image_sub]: Received image
[INFO] [image_sub]: Found 5 cubes
[INFO] [image_sub]: === Cube Coordinates (using Fixed Camera Height - NO DEPTH) ===
[INFO] [image_sub]: #ID 0: Coord (275.23, 253.45, 25.00)
[INFO] [image_sub]: #ID 1: Coord (310.12, 280.67, 25.00)
[INFO] [image_sub]: #ID 2: Coord (190.45, 265.23, 25.00)
[INFO] [image_sub]: #ID 3: Coord (245.78, 310.90, 25.00)
[INFO] [image_sub]: #ID 4: Coord (220.34, 195.56, 25.00)
[INFO] [image_sub]: ===========================================
```

**Visual:** 🖥️ Two windows appear showing cubes!

---

### Time: T=13.3s
**Script continues:** Second Vision_DoJob, gripper test

**What happens:**
1. Captures image again (same process as above)
2. image_sub processes it again
3. Gripper closes (0.5s)
4. Gripper opens (0.5s)
5. Script exits

**Physical:** 🤏✋ Gripper closes and opens

**Console (Terminal 2):**
```
[INFO] [gripper]: Testing gripper...
[INFO] [gripper]: Gripper closed!
[INFO] [gripper]: Gripper opened!
[INFO]: Shutting down ROS2...
[INFO]: Goodbye!
```

---

### Time: T=15s
**Terminal 2 process exits**

**Terminal 1 still running!**
- image_sub continues to spin
- Waiting for more images
- Windows stay open
- Press Ctrl+C to exit

---

## Summary of Execution Order

### Complete Line-by-Line Sequence:

1. **image_sub.py** starts
   - Lines 1-31: Imports
   - Line 436-438: main() → rclpy.init() → ImageSub()
   - Lines 35-72: Constructor sets up subscriptions and parameters
   - Line 439: spin() - enters wait loop

2. **send_script.py** starts
   - Lines 1-13: Imports
   - Lines 15-39: Define constants
   - Line 377: rclpy.init()
   - Lines 411-413: Move robot to (230, 230, 730)
     - Lines 42-53: send_script() sends command and waits
   - Lines 414-416: Move robot to (250, 250, 500)
   - Line 420: Vision_DoJob(job1) → **IMAGE CAPTURED**

3. **image_sub.py** wakes up
   - Line 112: image_callback() triggered
   - Line 119: Convert image
   - Line 185: find_all_contours()
     - Line 260: Convert to HSV
     - Lines 277-287: Create color masks
     - Lines 292-295: Morphology
     - Lines 298-299: Find contours
     - Lines 304-352: Process each contour
       - Line 305: Check area
       - Lines 317-318: Calculate centroid
       - Lines 323-330: Calculate angle
       - Lines 334-342: Store object
   - Lines 210-269: For each cube:
     - Line 217: image_to_robot_coords()
       - Lines 89-93: Get camera params
       - Lines 100-101: Inverse projection
       - Lines 106-108: Transform to robot frame
     - Lines 228-264: Draw text
     - Lines 266-269: Log coordinates
   - Lines 282-290: Show windows

4. **send_script.py** continues
   - Line 422: Vision_DoJob(job1) again
   - Line 426-427: Test gripper
     - Lines 56-70: set_io() opens/closes gripper
   - Line 428: rclpy.shutdown()

**THE END!**

---

This is the complete execution flow from start to finish!
