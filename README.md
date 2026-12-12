# Hungry Hungry Hippos with EV3 robots

CMPUT 312 final project. Two LEGO EV3 differential-drive robots compete to collect golf balls in a 1 x 1 m walled field. One overhead camera tracks the robots (ArUco markers) and the balls (colour thresholding). Each robot is controlled by its own laptop. A game lasts 3 minutes, and whoever has more balls in their basket at the end wins.

| Robot 1: box | Robot 2: claw |
|---|---|
| ![Robot 1](media/robot1.gif) | ![Robot 2](media/robot2.gif) |

- **Robot 1 (box):** ArUco marker 0. It lowers a box over the ball. Its basket is behind the top wall.
- **Robot 2 (claw):** ArUco marker 1. A claw closes around the ball. Its basket is behind the bottom wall.

## How it works

```
camera_server.py (lab computer)  -- video stream + shared game timer -->  both laptops

laptop:  controller.py -> vision.py        markers and balls -> poses in cm
                       -> localization.py  EKF: wheel encoders predict, camera corrects
                       -> avoidance.py     keeps clear of the walls and the other robot
                       -> server.py  == TCP ==  client.py -> vehicle.py   (EV3 brick)
```

1. **Vision.** Four corner markers (ids 2 to 5) give a homography from image pixels to field coordinates on the floor, which is used for the balls. Four raised markers (ids 6 to 9), at the same height as the robot markers, give a second homography for the robots so their poses aren't thrown off by parallax. Balls are found by HSV thresholding. A blob of touching balls is treated as a cluster, and the robot aims at its near edge.
2. **Localization.** An extended Kalman filter predicts the pose from the wheel encoders on every step and corrects it with the camera pose whenever there is a new frame.
3. **Control.** Position-based visual servoing (`w = K1*delta`, `v = K2*d*cos(delta)`) drives the robot to the nearest ball. A ball against a wall or in a corner is approached square, from a line-up point first. The box robot closes its arm when the ultrasonic sensor sees the ball and the camera agrees; the claw robot uses the camera alone. Then it carries the ball to its basket, lets go and backs away.
4. **Collision avoidance.** Every command is checked a short time ahead against the walls and the other robot's outline. If the robots get too close, both move apart, pause for a random time, and carry on.
5. **Game.** Both laptops read a shared timer from `camera_server.py`. Balls the other robot is about to grab are left alone. If no balls are visible, the robot drives home to see if any were hidden behind it. The brick plays sounds for ready, start, capture, delivery, win, lose and tie.

## Repository layout

```
code/
  brick/                copied onto each EV3
    client.py           TCP client, runs the commands from the laptop
    vehicle.py          motors, arm and sonar (has its own test menu)
    robot_config.py     ports, arm angles and wheel sizes per robot
  laptop/
    controller.py       game loop for one robot
    vision.py           camera thread: homographies, robot poses, balls
    localization.py     EKF
    avoidance.py        wall and robot-robot collision avoidance
    server.py           TCP server (has its own test menu)
    trajectory.py       logs the pose every step to a CSV
    plot_trajectory.py  plots one log
    config.py           laptop settings
  camera_server.py      streams the overhead camera and runs the game timer
  sounds.py             EV3 sounds (needed on the brick too)
  logs/                 trajectory logs from controller.py, our test runs, plot_trials.py
  aruco/                first ArUco experiments and the marker generator
  color_tracking*.py    Lab 3 colour tracking; color_tracking_hsv.py tunes the ball colour
media/                  photos, GIFs and printable ArUco markers
```

## Setup

**Laptops** (Python 3):

```
pip install opencv-contrib-python numpy requests matplotlib
```

**Lab computer** (the one with the camera): `pip install opencv-contrib-python flask`

**EV3 bricks** run ev3dev with the `ev3dev.ev3` Python library (Python 3.5, so no f-strings in the brick code). Copy `code/brick/` onto the brick with `code/sounds.py` one folder above it, since `client.py` imports `sounds` from its parent folder.

**Markers** come from the `DICT_4X4_50` dictionary and are in `media/aruco/`.

| Id | Placement |
|---|---|
| 0, 1 | top of robot 1 and robot 2, top edge toward the front, centred over the wheel axle |
| 2, 3, 4, 5 | field corners on the floor: top-left, top-right, bottom-right, bottom-left. The centre of each marker is the corner. |
| 6, 7, 8, 9 | raised to robot-marker height, 10 cm outside the left and right walls, level with the top and bottom corners |

Before running, check these settings:

- `laptop_ip` in `brick/robot_config.py`: the address of the laptop each brick connects to.
- Ball colour `BALL_HSV_LOW` / `BALL_HSV_HIGH` in `laptop/config.py`. Tune them with `python3 color_tracking_hsv.py` (close it before starting `vision.py` or `controller.py`, since both open the camera).
- `stop_cm`, `arm_range_cm` and the robot sizes in `laptop/config.py`, and the arm angles in `brick/robot_config.py`.
- Marker ids, ports, `WHEEL_DIAMETER`, `WHEEL_BASE` and `FULL_DEGREE` appear in both `brick/robot_config.py` and `laptop/config.py` and must match.

## Running a game

1. On the lab computer: `python3 camera_server.py`. It serves the stream and timer on port 8000. Forward that port to each laptop (we used an SSH tunnel) so they can reach it at `localhost:8000`.
2. On each laptop, from `code/laptop/`: `python3 controller.py <robot_id>`. It waits until it can see all eight field markers (2 to 9), its robot and a ball, then waits for the brick.
3. On each brick, from its `brick/` folder: `python3 client.py <robot_id>`. Move the arm by hand to its open (release) position and press Enter.
4. Each robot says "Ready" once it has its first pose. When both are ready, press Enter on robot 2's laptop to start the timer.
5. When the timer ends, type the winner (1, 2, or 0 for a tie) on each laptop and the robots celebrate or sulk.

Press `q` in the camera window to stop early. The laptop always has to start before the brick, because the brick connects to it.

### Testing one piece at a time

| Where | Command | Checks |
|---|---|---|
| Brick | `python3 vehicle.py 1` | motors, distances, arm and sonar (typed menu) |
| Laptop, then brick | `python3 server.py`, then `python3 client.py 1` | connection and messages (typed menu) |
| Laptop | `python3 vision.py` | camera, markers and balls, no robot needed |

## Laptop-brick protocol

The laptop sends `NAME,arg1,arg2` and the brick sends exactly one reply, `STATUS,encL,encR,sonar` (encoders in degrees, sonar in cm). There is no message framing, so the strict one-command-one-reply order is what keeps the messages apart. `EXIT` is the only command without a reply.

| Command | Effect |
|---|---|
| `MOVE,turn_deg,drive_cm` | turn in place, then drive straight (blocks) |
| `SPEED,left,right` | wheel speeds in deg/s until the next command |
| `STOP`, `STATUS` | stop the wheels / just reply |
| `GRAB`, `RELEASE` | close / open the arm |
| `ARM,angle,speed` | move the arm to an angle measured from its release position |
| `READY`, `START`, `GIVEUP`, `WIN`, `LOSE`, `TIE` | sounds (the last three also stop the wheels) |

If the laptop sends nothing for 0.4 s, the brick stops the wheels. The controller sends a command about every 0.1 s.

## Coordinates

Field frame in cm: origin at the centre of the bottom-left corner marker, x to the right, y up, theta in radians counter-clockwise from +x. The code in `code/aruco/` uses a different frame (origin top-left, y down, degrees clockwise), so don't mix the two.

## Logs and plots

Every run of `controller.py` writes a CSV to `code/logs/` with the EKF pose, the camera pose and the current phase at each step.

```
cd code/laptop
python3 plot_trajectory.py                 # newest log
python3 plot_trajectory.py ../logs/<file>.csv

cd code/logs
python3 plot_trials.py a.csv b.csv c.csv --title "Robot 1: corner" --out robot1_corner.png
```

`code/logs/` also holds the runs we used for evaluation, sorted into folders: balls in a corner and against a wall (three trials per robot), an EKF run and a robot-robot avoidance run.

## References

- Le et al. (2026), *Robust Localization and Motion Control for Sports Ball-Collection Robots via ArUco Marker and Odometry Fusion*: the EKF (equations 7 to 16).
- Fernandes et al. (2017), LEGO EV3 localization with AprilTags and an EKF: wheel encoder displacement (equation 2).
- CMPUT 312 course slides (PBVS control law) and Lab 3 code (client/server and colour tracking).
- OpenCV ArUco and homography tutorials, and Miguel Grinberg's Flask video streaming post (for `camera_server.py`).
