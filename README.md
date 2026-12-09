# Cruzr S2 Stereo Calibration Board Localization

This ROS 2 Humble and OpenCV demo estimates the pose of an AprilTag calibration board from rectified stereo images. The detector triangulates the tag corners in the left camera's optical frame, then uses the TF transform at the left image's timestamp to express the pose in `base_link`. Each capture can save the result as JSON, both camera images, corner overlays, and a standalone HTML viewer.

For the file tree and a guide to each directory, see [Project Structure](PROJECT_STRUCTURE.md).

## Build

Run these commands on an Ubuntu workstation with ROS 2 Humble, rosdep, and colcon installed. The Python OpenCV installation must provide `cv2.aruco`.

```bash
git clone https://github.com/wwhc411/cruzr_board_pose_demo.git
cd cruzr_board_pose_demo
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src --rosdistro humble -r -y
colcon build --base-paths src --symlink-install --packages-select cruzr_board_pose_demo
source install/local_setup.bash
```

## Use Rectified Images or a ROS Bag

Use left and right images rectified with the same stereo calibration, along with TF data for the image timestamps. Publish the images as `sensor_msgs/msg/CompressedImage` on `/board_demo/input/left/image_rect` and `/board_demo/input/right/image_rect`, respectively. Publishers can use `BEST_EFFORT` QoS. The image dimensions should match the `width` launch argument and the aspect ratio in the calibration file.

```bash
ros2 launch cruzr_board_pose_demo board_demo.launch.py \
  start_stereo_input:=false calibration:=/path/to/stereo_cam.yml
```

Source the same workspace in another terminal, then play the bag or start the image publishers. Check that the capture service is available and trigger one capture.

```bash
ros2 run cruzr_board_pose_demo capture_board --check
ros2 run cruzr_board_pose_demo capture_board
```

The default tag is AprilTag 16h5 ID 1, with a black border measuring 112 mm on each side. Change these settings in [board.yaml](src/cruzr_board_pose_demo/config/board.yaml). The result reports `pose.position_m` in meters and `pose.quaternion_xyzw` in xyzw order.

The calibration YAML must contain at least `size`, `P1`, `P2`, and `R1`. The translation terms in the last column of the projection matrices use the original device calibration's millimeter convention. Use [stereo_cam.example.yml](src/cruzr_board_pose_demo/config/stereo_cam.example.yml) only with synthetic images that match its projection parameters. For real camera images or ROS bags, use the calibration file from the device that recorded them.

Captures are saved to `~/ros2_training/day2_board/captures` by default. Open a completed capture's `view.html` directly, or run the server to display the latest capture.

```bash
ros2 run cruzr_board_pose_demo board_view_server
```

The viewer is available locally at `http://127.0.0.1:8766/` by default. Configure the capture directory, bind address, port, and displayed URL through `BOARD_DEMO_CAPTURE_ROOT`, `BOARD_DEMO_VIEWER_BIND`, `BOARD_DEMO_VIEWER_PORT`, and `BOARD_DEMO_VIEWER_URL`. The public viewer shows a coordinate grid, the board's axes, and the captured images. To use a compatible local model, set `BOARD_DEMO_VIEWER_ASSETS` to the directory containing `scene.json` and `meshes.bin.gz`.

## Run on a Cruzr S2 Robot

The live adapter on PC2 requires the robot's `shm_msgs` and `cruzr_tray_stereo` packages and the corresponding camera calibration. Set `BOARD_DEMO_CAMERA_SETUP` and `BOARD_DEMO_STEREO_SETUP` to the setup scripts for those dependencies, then source `tools/vision_env.bash`. Use the launch command above with `start_stereo_input:=true`.

On PC1, the robot's `cruzr_tray_dual_arm.head_observation` module controls the head. Set `BOARD_DEMO_MOTION_SETUP` and `BOARD_DEMO_VENDOR_SETUP` to configure `tools/motion_env.bash`. Set up SSH public-key authentication from PC1 to PC2 and add PC2's host key on PC1 before running an observation. The command needs PC2's SSH destination and port, along with the absolute path to the script on PC2 that loads ROS 2 and the workspace.

```bash
ros2 run cruzr_board_pose_demo observe_board --check \
  --pc2-host vision-operator@vision-host --pc2-port 22 \
  --pc2-env /path/on/pc2/cruzr_board_pose_demo/tools/vision_env.bash
```

You can also supply those values through `BOARD_DEMO_PC2_HOST`, `BOARD_DEMO_PC2_PORT`, and `BOARD_DEMO_PC2_ENV`. After the preflight check passes and the robot is ready for head motion, use `--site-confirmed` to take a live observation. If the head is already at the preset position, the command triggers the capture immediately.

## Five Diagnostic Exercises

`tools/make_cases.py` generates five standalone ROS 2 source packages and their repair patches from the standard package. Build and run one exercise at a time.

```bash
python3 tools/make_cases.py src/cruzr_board_pose_demo lab/cases lab/repairs
colcon build --base-paths lab/cases/F01 --build-base lab/F01/build \
  --install-base lab/F01/install --symlink-install --packages-select cruzr_board_pose_demo
```

In a new terminal, source ROS 2 and `lab/F01/install/local_setup.bash`. Follow the instructions above for rectified images or a live robot, adding `namespace:=lab` as needed. With this namespace, the capture service is `/lab/capture`.

| Exercise | Diagnostic symptom |
| --- | --- |
| F01 | The detector node does not start, so the capture service is unavailable. |
| F02 | An incorrect right-camera topic remapping prevents stereo pairing. |
| F03 | The right-camera subscription uses incompatible QoS settings. |
| F04 | The configured calibration board size is incorrect. |
| F05 | The TF transform to the target frame is unavailable. |

Apply the matching repair patch to the exercise package by running `patch -p1` inside its `cruzr_board_pose_demo/` directory. Then rebuild the package.

The project source is licensed under [Apache-2.0](LICENSE). Three.js and OrbitControls are distributed with their [MIT license notice](src/cruzr_board_pose_demo/viewer/THREE-LICENSE.txt).
