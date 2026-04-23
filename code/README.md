# 实验四检测包说明

这个 `code` 文件夹是一份可以直接拷到 Ubuntu 工作空间里的 ROS2 包代码。

## 1. 在 Ubuntu 上怎么使用

把当前 `code` 文件夹拷贝到你的工作空间里，并改名为 `detection`：

```bash
cp -r /path/to/exp4/code ~/exp1_ws/src/detection
```

然后进入工作空间编译：

```bash
source /opt/ros/humble/setup.bash
cd ~/exp1_ws
colcon build --packages-select detection
source install/setup.bash
```

## 2. 依赖安装

先安装 ROS2 和实验四需要的依赖：

```bash
sudo apt install ros-humble-cv-bridge ros-humble-message-filters
sudo apt install ros-humble-librealsense2\*
sudo apt install ros-humble-realsense2-\*
sudo apt install python3-opencv
python3 -m pip install open3d
```

如果老师机器上还没有 RealSense 驱动，也要先装好再继续。

## 3. 怎么运行

先启动 RealSense 相机：

```bash
ros2 launch realsense2_camera rs_launch.py pointcloud.enable:=true align_depth.enable:=true
```

再启动检测节点：

```bash
source /opt/ros/humble/setup.bash
source ~/exp1_ws/install/setup.bash
ros2 launch detection detect_cube.launch.py
```

## 4. 这个包里有什么

- `scripts/detect_cube.py`
  实验四主程序。负责订阅 RGB 图、深度图、相机内参，完成颜色分割、轮廓检测、3D 投影、ICP 配准和 TF 发布。

- `config/detect_cube_params.yaml`
  参数文件。主要放 topic 名字、HSV 阈值、深度范围、ICP 参数。

- `launch/detect_cube.launch.py`
  启动文件。用它来启动 `detect_cube.py`。

## 5. 上机时先调哪些参数

最先要调的是 `config/detect_cube_params.yaml` 里的这些内容：

- `rgb_topic`
- `depth_topic`
- `camera_info_topic`
- `hsv_lower_primary`
- `hsv_upper_primary`
- `hsv_lower_secondary`
- `hsv_upper_secondary`
- `min_contour_area`
- `icp_max_correspondence_distance`

## 6. 调参建议

1. 先确认 topic 名字对不对。
2. 再确认 HSV 阈值能不能把目标物块分出来。
3. 如果轮廓很多噪声，就适当调大 `min_component_area` 和 `min_contour_area`。
4. 如果点云配准不稳，再去调 `icp_max_correspondence_distance`。

## 7. 默认假设

当前参数文件默认按“红色物块”写的。

如果你们实验现场的物块不是红色，就优先修改 HSV 阈值，不要先怀疑主程序流程。
