# File Usage Order for TM5-900 Cube Stacking System

## Files in Your Project

Let's first list all the Python files in your send_script package:

```
/home/jetson/team11_ws/src/TM5-900/send_script/send_script/
├── __init__.py                    # Empty file (Python package marker)
├── image_sub.py                   # ✅ USED - Vision processing node
├── send_script.py                 # ✅ USED - Robot control script
├── calibration_capture.py         # Optional - For camera calibration
├── calibration_process.py         # Optional - For camera calibration
├── tm5_calibration_capture.py     # Optional - For camera calibration
├── cube_stacker.py                # Not currently used
└── cube_stacker_simple.py         # Not currently used
```

---

## Order of Execution (What You Actually Run)

### Step-by-Step Execution Order:

```
┌─────────────────────────────────────────────────────────────┐
│ PHASE 0: Setup (One-time, already done)                    │
│ ─────────────────────────────────────────────────────────── │
│ File: None needed (calibration already done)               │
│                                                             │
│ Camera calibration matrix already stored in:               │
│ - image_sub.py (lines 52-56)                               │
│ - send_script.py (lines 32-36)                             │
└─────────────────────────────────────────────────────────────┘
                          ↓
┌─────────────────────────────────────────────────────────────┐
│ PHASE 1: Start Vision System (Terminal 1)                  │
│ ─────────────────────────────────────────────────────────── │
│ Command: cd ~/team11_ws                                    │
│ Command: colcon build                                      │
│ Command: source install/setup.bash                         │
│ Command: ros2 run send_script image_sub                    │
│                                                             │
│ File Used: image_sub.py                                    │
│ Purpose: Wait for images and process them                  │
│ Status: RUNNING (stays active)                             │
└─────────────────────────────────────────────────────────────┘
                          ↓
┌─────────────────────────────────────────────────────────────┐
│ PHASE 2: Start Robot Control (Terminal 2)                  │
│ ─────────────────────────────────────────────────────────── │
│ Command: source install/setup.bash                         │
│ Command: ros2 run send_script send_script                  │
│                                                             │
│ File Used: send_script.py                                  │
│ Purpose: Control robot arm and trigger image capture       │
│ Status: RUNS and EXITS when done                           │
└─────────────────────────────────────────────────────────────┘
                          ↓
┌─────────────────────────────────────────────────────────────┐
│ PHASE 3: Communication Between Files                       │
│ ─────────────────────────────────────────────────────────── │
│ send_script.py → Robot → image_sub.py                      │
│                                                             │
│ 1. send_script.py sends Vision_DoJob command               │
│ 2. Robot captures and publishes image                      │
│ 3. image_sub.py receives and processes image               │
│ 4. image_sub.py logs cube coordinates                      │
│ 5. Both files continue running independently               │
└─────────────────────────────────────────────────────────────┘
```

---

## Detailed File Usage Timeline

### Timeline: What Happens When

```
Time    Terminal 1              Terminal 2              Files Active
────────────────────────────────────────────────────────────────────
T=0s    $ ros2 run send_script  (not started)          image_sub.py
        image_sub

        [image_sub.py loads]
        - Imports libraries
        - Creates node
        - Sets up subscriptions
        - Waits for images...

T=5s    [Still waiting...]      $ ros2 run send_script  image_sub.py
                                send_script             send_script.py

                                [send_script.py loads]
                                - Imports libraries
                                - Initializes ROS2

T=6s    [Still waiting...]      [Moving robot...]       image_sub.py
                                                        send_script.py

                                Robot moves to (230,230,730)

T=10s   [Still waiting...]      [Moving robot...]       image_sub.py
                                                        send_script.py

                                Robot moves to (250,250,500)

T=13s   [Still waiting...]      [Capturing image...]    image_sub.py
                                                        send_script.py

                                Vision_DoJob(job1) sent
                                Robot captures image
                                Robot publishes to topic

T=13.1s [IMAGE RECEIVED!]       [Waiting...]            image_sub.py ← ACTIVE
        [Processing...]                                 send_script.py

        image_sub.py:
        - image_callback() triggered
        - find_all_contours() called
        - Detect cubes
        - Calculate coordinates
        - Display windows
        - Log results

T=13.3s [Waiting for next       [Testing gripper...]    image_sub.py
        image...]                                       send_script.py

                                Gripper closes/opens

T=15s   [Still waiting...]      [Exiting...]            image_sub.py

                                rclpy.shutdown()
                                send_script.py exits ✗

T=16s   [Still waiting...]      (terminated)            image_sub.py

        Press Ctrl+C to exit
```

---

## Which Files Are Actually Used?

### ✅ Files You MUST Use (Currently Active)

#### 1. **image_sub.py**
- **When:** Run first (Terminal 1)
- **Command:** `ros2 run send_script image_sub`
- **Purpose:** Vision processing node
- **Stays running:** YES (until you press Ctrl+C)
- **What it does:**
  - Subscribes to camera images
  - Detects colored cubes
  - Calculates centroids
  - Transforms pixel → robot coordinates
  - Displays visualization windows
  - Logs cube positions

**Dependencies used by this file:**
```python
import rclpy                    # ROS2 Python library
from rclpy.node import Node     # Node base class
from sensor_msgs.msg import Image  # Image message type
from cv_bridge import CvBridge  # Image conversion
import cv2                      # OpenCV (computer vision)
import numpy as np              # Math operations
```

---

#### 2. **send_script.py**
- **When:** Run second (Terminal 2)
- **Command:** `ros2 run send_script send_script`
- **Purpose:** Robot control script
- **Stays running:** NO (exits after completion)
- **What it does:**
  - Moves robot to camera position
  - Triggers image capture
  - Tests gripper
  - (Could be extended for pick-and-stack)

**Dependencies used by this file:**
```python
import rclpy                    # ROS2 Python library
from tm_msgs.srv import *       # TM5-900 service types
import time                     # Sleep/delays
import cv2                      # OpenCV (for waitKey)
import numpy as np              # Math operations
```

---

### ❓ Files You MIGHT Use (Optional, Not Currently Active)

#### 3. **calibration_capture.py** (Optional)
- **When:** BEFORE first use (one-time setup)
- **Purpose:** Capture calibration images
- **Command:** `ros2 run send_script calibration_capture`
- **What it does:**
  - Moves robot to different positions
  - Captures images of chessboard
  - Saves images to disk
- **Status:** NOT NEEDED (calibration already done)

---

#### 4. **calibration_process.py** (Optional)
- **When:** AFTER capturing calibration images
- **Purpose:** Calculate camera matrix from images
- **Command:** `python3 calibration_process.py`
- **What it does:**
  - Reads chessboard images
  - Detects corners
  - Calculates camera intrinsic matrix
  - Calculates distortion coefficients
- **Status:** NOT NEEDED (calibration already done)

---

#### 5. **cube_stacker.py** (Future Use)
- **When:** For full autonomous stacking
- **Purpose:** Complete pick-and-stack implementation
- **Command:** `ros2 run send_script cube_stacker`
- **What it might do:**
  - Subscribe to cube coordinates
  - Plan pick-and-stack sequence
  - Execute full automation
- **Status:** NOT CURRENTLY USED (you'd need to implement this)

---

#### 6. **cube_stacker_simple.py** (Future Use)
- **When:** For simplified stacking logic
- **Purpose:** Basic pick-and-stack implementation
- **Command:** `ros2 run send_script cube_stacker_simple`
- **Status:** NOT CURRENTLY USED

---

## How Files Communicate

### Data Flow Between Files

```
┌──────────────────┐
│  send_script.py  │
│   (Terminal 2)   │
└────────┬─────────┘
         │
         │ (1) Sends command:
         │     Vision_DoJob(job1)
         ↓
    ┌────────┐
    │ Robot  │ ← TM5-900 hardware
    │  Arm   │
    └───┬────┘
        │
        │ (2) Publishes image to
        │     ROS2 topic 'techman_image'
        ↓
┌──────────────────┐
│  image_sub.py    │
│   (Terminal 1)   │
│                  │
│ Receives image → │
│ Processes it   → │
│ Logs coordinates │
└──────────────────┘
```

### Important: Files DO NOT directly communicate!
- They communicate through **ROS2 topics and services**
- `send_script.py` → Robot (via service)
- Robot → `image_sub.py` (via topic)
- They run as separate processes

---

## File Dependencies

### What Each File Needs

#### image_sub.py needs:
```
✓ ROS2 installed
✓ tm_msgs package (TM5-900 messages)
✓ OpenCV (cv2)
✓ NumPy
✓ cv_bridge
✓ Camera calibration matrix (hardcoded in file)
✓ Robot publishing to 'techman_image' topic
```

#### send_script.py needs:
```
✓ ROS2 installed
✓ tm_msgs package (TM5-900 messages)
✓ Robot running with services:
  - 'send_script' (for movement)
  - 'set_io' (for gripper)
```

---

## Execution Order Summary

### Step-by-Step: What You Actually Do

```bash
# ═══════════════════════════════════════════════════════════
# Step 1: Build the workspace (only needed after code changes)
# ═══════════════════════════════════════════════════════════
cd ~/team11_ws
colcon build

# ═══════════════════════════════════════════════════════════
# Step 2: Open TWO terminals
# ═══════════════════════════════════════════════════════════

# ────────────────────────────────────────────────────────────
# TERMINAL 1: Start vision system
# ────────────────────────────────────────────────────────────
cd ~/team11_ws
source install/setup.bash
ros2 run send_script image_sub

# Output:
# [INFO] [image_sub]: Node started
# [INFO] [image_sub]: Waiting for images...

# This terminal stays running!
# ────────────────────────────────────────────────────────────

# ────────────────────────────────────────────────────────────
# TERMINAL 2: Run robot control
# ────────────────────────────────────────────────────────────
cd ~/team11_ws
source install/setup.bash
ros2 run send_script send_script

# Output:
# [INFO] [arm]: Moving robot...
# [INFO] [arm]: Capturing image...
# [INFO] [gripper]: Testing gripper...
# [INFO]: Shutting down...

# This terminal exits when done!
# ────────────────────────────────────────────────────────────

# ────────────────────────────────────────────────────────────
# MEANWHILE IN TERMINAL 1:
# ────────────────────────────────────────────────────────────
# [INFO] [image_sub]: Received image
# [INFO] [image_sub]: Found 5 cubes
# [INFO] [image_sub]: #ID 0: Coord (275.23, 253.45, 25.00)
# [INFO] [image_sub]: #ID 1: Coord (310.12, 280.67, 25.00)
# ...
# ────────────────────────────────────────────────────────────

# ═══════════════════════════════════════════════════════════
# Step 3: Stop vision system (when done)
# ═══════════════════════════════════════════════════════════
# Press Ctrl+C in Terminal 1
```

---

## Common Scenarios

### Scenario 1: Basic Testing (Current Setup)

**Files used in order:**
1. `image_sub.py` - Start and keep running
2. `send_script.py` - Run once, triggers capture, exits

**Result:** See cube coordinates once

---

### Scenario 2: Multiple Captures

**Files used in order:**
1. `image_sub.py` - Start and keep running
2. `send_script.py` - Run, exits
3. `send_script.py` - Run again, exits
4. `send_script.py` - Run again, exits

**Result:** See cube coordinates multiple times (Terminal 1 updates each time)

---

### Scenario 3: Continuous Operation

**Files used in order:**
1. `image_sub.py` - Start and keep running
2. Modified `send_script.py` with loop - Keeps running

**Modified send_script.py:**
```python
def main(args=None):
    rclpy.init(args=args)

    while True:
        # Move to home position
        send_script("PTP(\"CPP\",230,230,730,-180,0,135,100,200,0,false)")

        # Capture image
        send_script("Vision_DoJob(job1)")
        time.sleep(2)  # Wait for processing

        # Pick and stack (your code here)
        # ...

        time.sleep(5)  # Wait before next cycle
```

**Result:** Continuous operation

---

### Scenario 4: Full Autonomous Stacking (Future)

**Files used in order:**
1. `image_sub.py` - Vision processing
2. `cube_stacker.py` - Main control loop (you need to write this)

**cube_stacker.py would:**
- Subscribe to cube coordinates from image_sub
- Plan pick sequence
- Execute pick-and-stack
- Loop until all cubes stacked

---

## File Interaction Diagram

```
┌─────────────────────────────────────────────────────────┐
│                    Your Computer                        │
│                                                         │
│  ┌────────────────┐         ┌──────────────────┐      │
│  │ Terminal 1     │         │  Terminal 2      │      │
│  ├────────────────┤         ├──────────────────┤      │
│  │ image_sub.py   │         │  send_script.py  │      │
│  │                │         │                  │      │
│  │ [Running]      │         │  [Runs & Exits]  │      │
│  └────────┬───────┘         └────────┬─────────┘      │
│           │                          │                 │
│           │    ROS2 Middleware       │                 │
│           │    (Topics/Services)     │                 │
│           │  ┌──────────────────┐    │                 │
│           └──┤ techman_image    ├────┘                 │
│              │ (Image topic)    │                      │
│           ┌──┤ send_script      │────┐                 │
│           │  │ (Service)        │    │                 │
│           │  │ set_io           │    │                 │
│           │  │ (Service)        │    │                 │
│           │  └──────────────────┘    │                 │
└───────────┼──────────────────────────┼─────────────────┘
            │                          │
            │   Network Connection     │
            │                          │
┌───────────┼──────────────────────────┼─────────────────┐
│           │     Lab Computer         │                 │
│           │                          │                 │
│           │  ┌──────────────────┐    │                 │
│           └──┤   TM5-900 Robot  ├────┘                 │
│              │                  │                      │
│              │  • Camera        │                      │
│              │  • Arm motors    │                      │
│              │  • Gripper       │                      │
│              │  • Controllers   │                      │
│              └──────────────────┘                      │
└─────────────────────────────────────────────────────────┘
```

---

## Summary

### Files You Actually Use:

| File | Order | Terminal | Status | Purpose |
|------|-------|----------|--------|---------|
| `image_sub.py` | 1st | Terminal 1 | Running | Vision processing |
| `send_script.py` | 2nd | Terminal 2 | Exits | Robot control |

### Files You Don't Currently Use:

| File | Purpose | When to Use |
|------|---------|-------------|
| `calibration_*.py` | Camera calibration | Already done (skip) |
| `cube_stacker*.py` | Full automation | Future implementation |
| `__init__.py` | Package marker | Never run directly |

### Key Points:

1. **Two files, two terminals** - They run simultaneously
2. **image_sub.py stays running** - Waits for images
3. **send_script.py runs once** - Triggers capture and exits
4. **No direct communication** - Files talk via ROS2
5. **Order matters** - Start image_sub first!

---

## Quick Reference

### To run the current system:

```bash
# Terminal 1
ros2 run send_script image_sub    # Starts, stays running

# Terminal 2 (after Terminal 1 is ready)
ros2 run send_script send_script  # Runs once, exits
```

**That's it!** Only two files are actively used in your current setup.
