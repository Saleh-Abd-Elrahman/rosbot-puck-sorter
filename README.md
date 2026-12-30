# ROSbot Puck Sorter

A mobile robot that finds red, green and blue pucks, picks them up one at a time, and delivers each one to the corner with its matching ArUco marker. It steers from the camera image alone: no map, no localisation, no waypoints.

Built with Python, ROS 1 and OpenCV.

| Puck | Delivered to |
|---|---|
| Red | ArUco marker 1 |
| Green | ArUco marker 2 |
| Blue | ArUco marker 3 |

## How it works

Everything runs in one ROS node, [`pick_and_place.py`](rosbot_puck_sorter/scripts/pick_and_place.py), as a state machine that repeats for each colour:

1. **Scan:** turn on the spot at startup to look around.
2. **Hunt the puck:** find the largest blob of the target colour (HSV mask), steer to keep it centred, and slow down as it fills more of the image.
3. **Grab:** drive forward briefly, close the gripper, and check the servo load to see whether the puck is held.
4. **Find the marker:** turn until the right ArUco marker (`DICT_4X4_50`) is visible, then drive to it.
5. **Line up and drop:** centre on the yellow drop square, stop when the front range sensors read under 30 cm, open the gripper and back away.

The node also draws an approximate top-down path of the robot, estimated from its own velocity commands.

## Run it

You need a ROS 1 catkin workspace, OpenCV with the ArUco module, and a robot with a camera, a gripper and front range sensors.

Start the robot base, the camera and the gripper's serial connection:

```bash
rosrun rosserial_python serial_node.py /dev/ttyUSB0
```

Then build and launch:

```bash
catkin_make
source devel/setup.bash
roslaunch rosbot_puck_sorter mission.launch
```

To watch the path:

```bash
rqt_image_view /pick_and_place/path_image
```

If the robot's computer has a display, the camera view and path open in their own windows.

## Topics

| Topic | Type | Direction | Use |
|---|---|---|---|
| `/camera/color/image_2fps/compressed` | `CompressedImage` | in | Camera frames |
| `/range/fl`, `/range/fr` | `Range` | in | Front distance |
| `/servoLoad` | `Float32` | in | Grip check |
| `/cmd_vel` | `Twist` | out | Driving |
| `/servo` | `UInt16` | out | Gripper angle |
| `/pick_and_place/path_image` | `Image` | out | Path drawing |

## Tuning

Colour ranges, speeds, gripper angles and target sizes are set at the top of the `PickAndPlace` class. Expect to adjust the HSV ranges for your lighting.
