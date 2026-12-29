# Task 8: Vision Basics

## Goal
Calibrate the camera, detect an ArUco marker and use its pose to correct the robot's position.

## Method
- Simulation: TurtleBot3 Waffle Pi in Gazebo.
- Calibration: chessboard moved through 20 poses (assets/auto_capture.py).
- Detection: DICT_4X4_50, ID 0, 0.2 m marker, pose from solvePnP.
- Correction: position from the marker's known location, heading from odometry.

## Results
- Calibration: 16 of 20 images used, RMS 0.118 px, fx = 531.0, fy = 531.2.
- Detection: marker 0.93 m ahead of the camera.
- Correction: robot teleported to (-0.20, 0.10). Odometry read (0.00, 0.00);
  the marker estimate was (-0.21, 0.10).

## Problems and fixes
- OpenCV 4.6.0 missed the marker until minMarkerDistanceRate was set to 0.02.
- The marker angle was unreliable head-on (4 deg error, about 8 cm in y),
  so heading is taken from odometry.

## Limitations
- Heading drift is not corrected.
- The marker's world position is hard-coded.
- Tested in simulation with a single move.
