# Hungry Hungry Hippos with EV3 robots

CMPUT 312 final project. Two LEGO EV3 robots compete for 3 minutes to collect golf balls in a 1 x 1 m field, guided by one overhead camera. Robot 1 (box, marker 0) drops balls behind the top wall; robot 2 (claw, marker 1) behind the bottom wall.

**Report:** _link coming soon_

| Robot 1: box | Robot 2: claw |
|---|---|
| ![Robot 1](media/robot1.gif) | ![Robot 2](media/robot2.gif) |

## How it works

- **Vision** (`vision.py`): ArUco markers give a homography from the image to the field in cm, and the balls are found by colour.
- **Localization** (`localization.py`): an EKF predicts the pose from the wheel encoders and corrects it with the camera.
- **Control** (`controller.py`): visual servoing to the nearest ball, grab, drive to the basket, repeat until time runs out.
- **Collision avoidance** (`avoidance.py`): keeps the robot clear of the walls and the other robot.

`code/laptop/` runs on each laptop, `code/brick/` (plus `code/sounds.py` one folder up) on each EV3, and `code/camera_server.py` on the lab computer, which streams the camera and runs the shared game timer.

## Running a game

Install on the laptops: `pip install opencv-contrib-python numpy requests matplotlib` (the lab computer also needs `flask`).

1. Lab computer: `python3 camera_server.py`, then forward port 8000 to each laptop (we used an SSH tunnel).
2. Each laptop, in `code/laptop/`: `python3 controller.py <robot_id>`
3. Each brick, in `brick/`: `python3 client.py <robot_id>`, put the arm in its open position by hand and press Enter.
4. When both robots say "Ready", press Enter on robot 2's laptop to start the timer.

Each part can be tested alone: `python3 vehicle.py 1` on the brick, `python3 vision.py` on the laptop, or `python3 server.py` with `client.py`.

Settings are in `code/laptop/config.py` and `code/brick/robot_config.py`. The values that appear in both files must match.

## Logs

Each game saves a CSV of the robot's path to `code/logs/`. Plot it with `python3 plot_trajectory.py` (from `code/laptop/`) or overlay several runs with `code/logs/plot_trials.py`.

## References

- Le et al. (2026), *Robust Localization and Motion Control for Sports Ball-Collection Robots via ArUco Marker and Odometry Fusion* (EKF)
- Fernandes et al. (2017), LEGO EV3 localization with AprilTags and an EKF (encoder model)
- CMPUT 312 course slides and Lab 3 code
