# Project Structure

See the [README](README.md) for build and run instructions.

## File Tree

```text
cruzr_board_pose_demo/
├── .gitattributes
├── .gitignore
├── LICENSE
├── PROJECT_STRUCTURE.md
├── README.md
├── src/
│   └── cruzr_board_pose_demo/
│       ├── config/
│       │   ├── board.yaml
│       │   └── stereo_cam.example.yml
│       ├── cruzr_board_pose_demo/
│       │   ├── __init__.py
│       │   ├── detector.py
│       │   ├── geometry.py
│       │   ├── live.py
│       │   ├── observation.py
│       │   ├── operator.py
│       │   ├── ros_support.py
│       │   ├── scene_state.py
│       │   ├── viewer.py
│       │   ├── viewer_address.py
│       │   └── viewer_http.py
│       ├── launch/
│       │   └── board_demo.launch.py
│       ├── package.xml
│       ├── resource/
│       │   └── cruzr_board_pose_demo
│       ├── setup.cfg
│       ├── setup.py
│       └── viewer/
│           ├── OrbitControls.js
│           ├── THREE-LICENSE.txt
│           ├── app.mjs
│           ├── index.html
│           ├── scene.json
│           └── three.module.js
└── tools/
    ├── make_cases.py
    ├── motion_env.bash
    ├── start_board_view_server.bash
    ├── vision_env.bash
    └── vision_viewer_env.bash
```

## What Each Directory Does

| Directory | Purpose and tasks |
| --- | --- |
| `./` | Holds the project documentation, license, and Git settings for line endings and ignored files. |
| `src/` | Holds the ROS 2 workspace source. The build command points colcon at this directory. |
| `src/cruzr_board_pose_demo/` | Contains the installable ROS 2 package. `package.xml` declares the dependencies, and the setuptools files register the Python executables and install the launch files, configuration, and viewer assets. |
| `src/cruzr_board_pose_demo/config/` | Defines the AprilTag ID and size, target frame, and detection thresholds in `board.yaml`. It also provides a synthetic stereo calibration example. |
| `src/cruzr_board_pose_demo/cruzr_board_pose_demo/` | Implements live stereo rectification, image pairing, AprilTag detection, stereo triangulation, and TF conversion. It also provides the capture and observation commands, the standalone HTML exporter, and the HTTP server for completed captures. |
| `src/cruzr_board_pose_demo/launch/` | Starts the detector and optionally the live stereo adapter. The launch file passes calibration and frame settings to the nodes and remaps the detector's stereo inputs. |
| `src/cruzr_board_pose_demo/resource/` | Contains the package marker that lets the ament resource index locate the installed package. |
| `src/cruzr_board_pose_demo/viewer/` | Contains the HTML template, viewer JavaScript, default scene, and bundled Three.js assets. The viewer displays pose values, board axes, camera images, and corner overlays. |
| `tools/` | Provides shell scripts to load the motion and vision environments and start the viewer server. `make_cases.py` generates five standalone diagnostic exercises and their repair patches. |

Colcon creates `build/`, `install/`, and `log/` when you build the workspace. The exercise command in the README writes its generated packages and patches to `lab/cases/` and `lab/repairs/`.
