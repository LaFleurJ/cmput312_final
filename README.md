# Hungry Hungry Hippos with EV3 robots

CMPUT 312 final project, inspired by the board game Hungry Hungry Hippos.

**Presentation:** [slides](https://docs.google.com/presentation/d/1X9IDa9VodzDzz0PBZGUR_EODNnZBZ3Wz0-Av3GLYgJQ/edit?usp=sharing) <br>
**Report:** [report](https://docs.google.com/document/d/1k8qzh1b0GXdSEqDIclk9h73mXbmfmCCBZMl49AFWgMM/edit?usp=sharing)

![Full demo run](media/demo.gif)

## Introduction

Two LEGO EV3 robots compete to collect golf balls scattered around a 1 x 1 m walled field. Each robot plays independently, with its own laptop and its own controller. Using an overhead camera, each robot finds the nearest ball, drives to it, grabs it and carries it back to its own basket, while staying out of the other robot's way. After 4 minutes (in the demo), the robot with more balls in its basket wins.

- **Robot 1 (box):** lowers a box over the ball and delivers to the basket behind the top wall.
- **Robot 2 (claw):** closes a claw around the ball and delivers to the basket behind the bottom wall.

| Robot 1: box | Robot 2: claw |
|---|---|
| <img src="media/robot1.gif" alt="Robot 1" width="250"> | <img src="media/robot2.gif" alt="Robot 2" width="250"> |

### Workspace

<img src="media/IMG_9111.jpg" alt="Overhead view of the field with the baskets, balls and ArUco markers" width="400">

The field seen from the overhead camera. The baskets are at the top and bottom. The ArUco markers at the corners map the camera image to the field in cm.

## How it works

- **Vision** (`vision.py`): ArUco markers give a homography from the image to the field in cm, and the balls are found by colour.
- **Localization** (`localization.py`): an EKF predicts the pose from the wheel encoders and corrects it with the camera.
- **Control** (`controller.py`): visual servoing to the nearest ball, grab, drive to the basket, repeat until time runs out.
- **Collision avoidance** (`avoidance.py`): keeps the robot clear of the walls and the other robot.

`code/laptop/` runs on each laptop, and `code/brick/` (plus `code/sounds.py` one folder up) runs on each EV3. `code/camera_server.py` runs on the lab computer. It streams the camera and runs the shared game timer.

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
