# stretch_grasp

Click an object in a camera image, and Stretch 4 moves to a *pre-grasp* pose: the gripper 15 cm in front of the object, pointing at it. Closing in and grasping is left to you.

Inverse kinematics comes from [stretch4_kinematics](https://pypi.org/project/hello-robot-stretch4-kinematics/), for the SG4 gripper.

> **The arm does not avoid obstacles.** Only the base does. Keep the run-stop within reach, and keep the space between the robot and the object clear.

## Try it

Home the robot first, then:

```bash
ros2 launch stretch_grasp pregrasp.launch.py
```

This starts the driver, cameras and lidars, and opens a window. Click an object. The image is tinted by distance, from red (near) to blue (far), where a click is accurate to about 5 cm, and dark elsewhere. Clicking a dark spot tells you why; if it is only inaccurate, click it again to go there anyway. The green cross-hair stays on what you clicked as the robot moves, and in the other cameras.

Keys `1` to `4` switch between the right, left and center head cameras and the gripper camera, `d` turns the tint on and off, `space` stops the robot, and `q` quits.

| Argument | Default | |
| :--- | :--- | :--- |
| `use_nav2` | `false` | Drive to the object with Nav2, around obstacles. Needs `map:=<map>.yaml`, and the robot localized on it. Otherwise it drives in a straight line, up to 2.5 m. |
| `use_obstacle_avoidance` | `true` | Run the base through the collision monitor, and stop it 10 cm short of obstacles. It does not steer around them; that takes `use_nav2`. With Nav2, this covers the final approach. |
| `launch_robot` | `true` | Set to `false` if the driver, cameras and lidars are already running. |
| `use_click_ui` | `true` | Open the window to click in. |

```bash
# Around obstacles, on a map
ros2 launch stretch_grasp pregrasp.launch.py use_nav2:=true map:=${HELLO_FLEET_PATH}/maps/<map_name>.yaml
# Straight there, with nothing to stop it
ros2 launch stretch_grasp pregrasp.launch.py use_obstacle_avoidance:=false
```

[stretch4_web_teleop](https://github.com/hello-robot/stretch4_web_teleop) starts these nodes itself, for its Pre-grasp button.

## How it moves

It aims for the arm to be about half extended, which leaves it room to close in on the object. If the object is already within that reach, the base only turns. Otherwise:

1. Retract the arm, if the base is going to drive more than 50 cm, turn more than 30 degrees, or use Nav2.
1. Drive to 30 cm short of the final position, with Nav2 or in a straight line.
1. Raise the arm to the height of the object.
1. Drive the last 30 cm.
1. Solve the arm again for where the base really ended up, and extend.

If something blocks the base but the arm can still reach, it carries on from there.

For smaller motions the arm stays as it is while the base drives and turns. With obstacle avoidance, the base keeps the gripper clear of what is ahead of it, but nothing checks what the arm sweeps through as the base turns. The thresholds are `retract_drive_distance` and `retract_turn_angle` in the config.

With obstacle avoidance, the base stops 10 cm short of anything in front of it, as seen in `/scan_filtered`. On the way to the object this includes the gripper, which sticks out in front of the base. On the last 30 cm the arm is above the table, so only the base counts.

Distances, speeds and gripper angles are in [config/pregrasp.yaml](config/pregrasp.yaml).

It moves slowly unless a goal sets its own speeds, as web teleop does to follow its speed setting. Nav2 drives at the speed set in its own parameters.

## Use it from your own code

| Name | Type | Node |
| :--- | :--- | :--- |
| `/rgbd_lookup/pixel_to_point` | [PixelToPoint](srv/PixelToPoint.srv) service | `rgbd_lookup.py`: the 3D point behind a pixel, and how accurate it is |
| `/rgbd_lookup/depth_map` | [DepthMap](srv/DepthMap.srv) service | `rgbd_lookup.py`: distance and accuracy all over an image |
| `/rgbd_lookup/point_to_pixel` | [PointToPixel](srv/PointToPixel.srv) service | `rgbd_lookup.py`: where a 3D point is in a camera image, as of that image's stamp |
| `/stretch_grasp/move_to_pregrasp` | [MoveToPregrasp](action/MoveToPregrasp.action) action | `pregrasp_server.py`: moves the robot to a 3D point |

Each action goal can set its own speeds, and turn Nav2 and obstacle avoidance on or off for itself:

```bash
ros2 action send_goal --feedback /stretch_grasp/move_to_pregrasp stretch_grasp/action/MoveToPregrasp \
  "{target: {header: {frame_id: base_footprint}, point: {x: 1.0, y: 0.0, z: 0.8}}, use_nav2: 2, use_obstacle_avoidance: 1}"
```

Depth for the gripper camera is its own depth image. The head cameras have none, so theirs comes from the lidars.

## Accuracy

The accuracy shown is an estimate. It grows with distance, and at the edges of objects. Get closer for a better one.

It assumes that the cameras and lidars are calibrated to within 0.5 degrees of each other, about 3 cm at 3 m. To check, look at the tint: its outlines should match the objects in the image. If they are all shifted the same way, calibrate the head cameras again.

The left and right head cameras are placed by `camera_extrinsics.yaml` in the robot's `calibration_cameras` folder, not by the URDF. If only the center camera was calibrated again, the URDF has the other two in their old place.

## Troubleshooting

| Message | What to do |
| :--- | :--- |
| No depth at that point | The lidars or the depth camera see nothing there. Small, shiny, black and transparent objects are hard. Click another part of the object. |
| No lidar scans | Obstacle avoidance needs `/scan_filtered`. Check that the lidars are running. |
| No camera info from gripper | The gripper camera is not calibrated. Run `REx_camera_calibrate --gripper`. |
| No transform from ... to wheel_odom | Start the driver with `broadcast_odom_tf:=True`. |
| The collision monitor is not running | Start it, or use `use_obstacle_avoidance:=false`. |

## Tests

```bash
colcon test --packages-select stretch_grasp --event-handlers console_direct+
```

They use a fake robot on their own ROS domain, so they are safe to run on a real one.
