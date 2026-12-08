# Cruzr S2 双目标定板定位

基于 ROS 2 Humble 和 OpenCV，用左右两路校正图定位 AprilTag 标定板。节点通过双目三角化得到标定板相对于左目光学坐标系的位姿，再用左图采集时刻的 TF 转换到 `base_link`。单次采集可以保存结果 JSON、左右图、角点叠加图和可离线打开的 HTML。

## 构建

在已安装 ROS 2 Humble、rosdep 和 colcon 的 Ubuntu 工作站中执行。OpenCV 的 Python 模块需要提供 `cv2.aruco`。

```bash
git clone https://github.com/wwhc411/cruzr_board_pose_demo.git
cd cruzr_board_pose_demo
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src --rosdistro humble -r -y
colcon build --base-paths src --symlink-install --packages-select cruzr_board_pose_demo
source install/local_setup.bash
```

## 使用校正图或录包

准备由同一套标定参数生成的左右校正图和对应时间戳的 TF。左右图使用 `sensor_msgs/msg/CompressedImage`，话题分别为 `/board_demo/input/left/image_rect` 和 `/board_demo/input/right/image_rect`。发布端可用 `BEST_EFFORT`，图像尺寸应与启动参数 `width` 及标定文件的宽高比相符。

```bash
ros2 launch cruzr_board_pose_demo board_demo.launch.py \
  start_stereo_input:=false calibration:=/path/to/stereo_cam.yml
```

在另一个加载了同一工作区的终端播放录包或启动图像发布者，再触发一次采集。

```bash
ros2 run cruzr_board_pose_demo capture_board --check
ros2 run cruzr_board_pose_demo capture_board
```

默认使用 AprilTag 16h5 的 ID 1，黑框边长为 112 mm。可在 [board.yaml](src/cruzr_board_pose_demo/config/board.yaml) 中修改。返回的 `pose.position_m` 以米为单位，`pose.quaternion_xyzw` 按 xyzw 排列。标定 YAML 至少需包含 `size`、`P1`、`P2` 和 `R1`，投影矩阵最后一列沿用原设备标定格式的毫米单位。[stereo_cam.example.yml](src/cruzr_board_pose_demo/config/stereo_cam.example.yml) 是合成双目样例，仅用于匹配其投影参数的合成图像。处理真机图像或录包时，使用采集设备的标定文件。

默认采集目录为 `~/ros2_training/day2_board/captures`。直接打开完成记录中的 `view.html`，或让服务器展示最新记录。

```bash
ros2 run cruzr_board_pose_demo board_view_server
```

本机地址默认为 `http://127.0.0.1:8766/`。`BOARD_DEMO_CAPTURE_ROOT`、`BOARD_DEMO_VIEWER_BIND`、`BOARD_DEMO_VIEWER_PORT` 和 `BOARD_DEMO_VIEWER_URL` 可用于配置部署。公开版网页展示通用坐标网格、标定板坐标轴和采集图像。若现场已有可用的原格式模型，可用 `BOARD_DEMO_VIEWER_ASSETS` 指向包含 `scene.json` 和 `meshes.bin.gz` 的目录。

## Cruzr S2 实机

PC2 实时适配节点需要现场的 `shm_msgs`、`cruzr_tray_stereo` 和对应相机标定。可通过 `BOARD_DEMO_CAMERA_SETUP` 和 `BOARD_DEMO_STEREO_SETUP` 指定两个依赖环境的 setup 脚本，再加载 `tools/vision_env.bash`。启动命令沿用上例，并启用 `start_stereo_input:=true`。

PC1 的头部控制由现场的 `cruzr_tray_dual_arm.head_observation` 提供，可用 `BOARD_DEMO_MOTION_SETUP` 和 `BOARD_DEMO_VENDOR_SETUP` 配置 `tools/motion_env.bash`。在 PC1 预先配置 PC2 的 SSH 公钥认证及主机密钥。观测入口需要 PC2 的 SSH 地址和端口，以及 PC2 上用于加载 ROS 2 与工作区的脚本绝对路径。

```bash
ros2 run cruzr_board_pose_demo observe_board --check \
  --pc2-host vision-operator@vision-host --pc2-port 22 \
  --pc2-env /path/on/pc2/cruzr_board_pose_demo/tools/vision_env.bash
```

也可通过 `BOARD_DEMO_PC2_HOST`、`BOARD_DEMO_PC2_PORT`、`BOARD_DEMO_PC2_ENV` 提供同样的值。确认现场具备头部运动条件、预检通过后，使用 `--site-confirmed` 发起真实观测。头部已在预设位置时会直接触发采集。

## 五个诊断案例

`tools/make_cases.py` 从标准包生成五份独立的 ROS 2 源码和对应修复补丁。每次只构建和运行一个案例。

```bash
python3 tools/make_cases.py src/cruzr_board_pose_demo lab/cases lab/repairs
colcon build --base-paths lab/cases/F01 --build-base lab/F01/build \
  --install-base lab/F01/install --symlink-install --packages-select cruzr_board_pose_demo
```

在新终端加载 ROS 2 和 `lab/F01/install/local_setup.bash`，沿用上面的校正图或实机启动方式，按需要加上 `namespace:=lab`。使用该命名空间时，采集服务为 `/lab/capture`。

| 案例 | 诊断现象 |
| --- | --- |
| F01 | 检测节点未启动，采集服务不可用 |
| F02 | 右目话题重映射错误，无法配对 |
| F03 | 右目订阅 QoS 不兼容 |
| F04 | 标定板尺寸配置错误 |
| F05 | 缺少目标坐标系的 TF |

修复补丁以故障包为基线，可在对应案例的 `cruzr_board_pose_demo/` 下用 `patch -p1` 应用，再重新构建。

项目源码沿用 [Apache-2.0](LICENSE)。网页附带的 Three.js 和 OrbitControls 适用各自的 [MIT 许可声明](src/cruzr_board_pose_demo/viewer/THREE-LICENSE.txt)。
