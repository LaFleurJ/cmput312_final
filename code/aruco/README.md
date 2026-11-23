For the ArUco code:

workspace.py
- use for the homography of the space
- get_homography gets the homography matrix, needed as param in other functions
    - need all corner markers to be detected
- pixel_to_workspace can be used for passing in other pixel coordinates (like the balls)

robot_position.py
- use to get robot positions
    - dictionary with "pixel" having the pixel coords, 
    - "workspace" having the real-world coords, and 
    - "theta" for the orientaion (degrees)

I used:
(0,0) is the top left workspace corner, 
theta 0 = facing right, clock-wise for pos deg changes

actual workspace measure dim are global variables in workspace.py
I used the centre of the marker to indicate a corner of the workspace (can change if hard to set up like this).

Copies of the gen aruco markers in media folder
0 - robot 1
1 - robot 2
2 - top left corner
3 - top right corner
4 - bottom right corner
5 - bottom left corner