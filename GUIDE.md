# 实验4 上机操作指南

本文档面向实验 4 上机与课堂演示，目标是帮助你按 `Task1` 到 `Task5` 逐步完成：

1. 读取并显示 `RGB-D` 数据
2. 分割物块平面
3. 将平面投影为 3D 点云
4. 使用 `ICP` 估计平面方向
5. 发布 `cube` 的 `TF`

---

## 1. 当前目录里哪些文件最重要

- `exp4-detection-2026春.pdf`
  - 本次实验课件
- `README_exp4.md`
  - 老师给的简版实验说明
- `code/`
  - 当前已经整理好的 ROS2 包代码快照
- `code/scripts/detect_cube.py`
  - 主程序
- `code/config/detect_cube_params.yaml`
  - 参数文件
- `code/launch/detect_cube.launch.py`
  - 启动文件

---

## 2. 传到 Ubuntu 后怎么整理

建议把整个 `exp4` 目录先传到 Ubuntu，再把 `code` 放进工作空间。

假设你已经把当前目录传到 Ubuntu 上的 `~/exp4`：

```bash
mkdir -p ~/exp1_ws/src
cp -r ~/exp4/code ~/exp1_ws/src/detection
```

说明：

- 当前 `code` 文件夹本身就是一个 ROS2 包快照。
- 拷贝到工作空间后，包名应为 `detection`。

---

## 3. Ubuntu 依赖安装

先安装 ROS2 和实验四用到的依赖：

```bash
source /opt/ros/humble/setup.bash
sudo apt update
sudo apt install -y ros-humble-cv-bridge ros-humble-message-filters
sudo apt install -y ros-humble-librealsense2\*
sudo apt install -y ros-humble-realsense2-\*
sudo apt install -y python3-opencv
python3 -m pip install open3d
```

如果远程桌面环境里 `OpenCV` 或 `Open3D` 窗口不显示，可再检查：

```bash
echo $DISPLAY
echo $XDG_SESSION_TYPE
```

课件里建议加入：

```bash
export XDG_SESSION_TYPE=x11
```

---

## 4. 编译步骤

```bash
source /opt/ros/humble/setup.bash
cd ~/exp1_ws
colcon build --packages-select detection
source install/setup.bash
```

如果编译报缺依赖，优先检查：

- `cv_bridge`
- `message_filters`
- `open3d`
- `realsense2_camera`

---

## 5. 建议终端分工

建议至少开 3 个终端。

### 终端 A：启动 RealSense

```bash
source /opt/ros/humble/setup.bash
ros2 launch realsense2_camera rs_launch.py pointcloud.enable:=true align_depth.enable:=true
```

### 终端 B：运行实验节点

```bash
source /opt/ros/humble/setup.bash
source ~/exp1_ws/install/setup.bash
ros2 launch detection detect_cube.launch.py
```

### 终端 C：辅助检查

常用命令：

```bash
source /opt/ros/humble/setup.bash
source ~/exp1_ws/install/setup.bash
ros2 topic list
ros2 topic echo /camera/camera/color/camera_info --once
```

如果需要检查 `TF`：

```bash
ros2 run tf2_ros tf2_echo camera_color_optical_frame cube
```

---

## 6. `task_stage` 是怎么用的

当前代码已经支持按任务阶段单独运行。

`task_stage` 含义如下：

- `1`：只做图像读取和 `OpenCV` 可视化
- `2`：做到颜色分割和轮廓检测
- `3`：做到平面点云生成和 `Open3D` 可视化
- `4`：做到 `ICP` 配准，但不发布 `TF`
- `5`：完整流程，包含 `TF` 发布

通用运行方式：

```bash
ros2 launch detection detect_cube.launch.py task_stage:=1
```

如果你不想开窗口，可以加：

```bash
show_debug_windows:=false
```

如果你只想用 `OpenCV`，不想弹出 `Open3D` 窗口，可以加：

```bash
visualize_open3d:=false
```

---

## 7. Task1：订阅 RGB、Depth、CameraInfo，并用 OpenCV 可视化

### 7.1 运行命令

```bash
source /opt/ros/humble/setup.bash
source ~/exp1_ws/install/setup.bash
ros2 launch detection detect_cube.launch.py task_stage:=1
```

### 7.2 你应该看到什么

会弹出一个 `OpenCV` 窗口：

- 左边是 `RGB` 图像
- 右边是深度图的伪彩色可视化

当前代码里，Task1 的窗口名是：

- `task1_rgb_depth_debug`

### 7.3 OpenCV 可视化到底是怎么做的

主程序先用 `CvBridge` 把 ROS 图像消息转成 `numpy` 数组，再用 `cv2.imshow()` 显示。

对应逻辑在：

- `code/scripts/detect_cube.py`

其中流程是：

1. `imgmsg_to_cv2()` 把 `sensor_msgs/Image` 转成 `OpenCV` 图像
2. `create_depth_visualization()` 把深度图转成伪彩色图
3. `show_task1_debug()` 用 `cv2.imshow()` 拼接显示

### 7.4 Task1 验收标准

- 节点能启动
- 能看到彩色图窗口刷新
- 能看到深度伪彩图刷新
- 终端里不持续报 `CvBridge` 错误
- `camera_info` 到达后，不再反复提示内参缺失

### 7.5 如果 Task1 失败先查什么

1. `ros2 topic list` 里有没有下面 3 个 topic：

```bash
/camera/camera/color/image_raw
/camera/camera/aligned_depth_to_color/image_raw
/camera/camera/color/camera_info
```

2. 相机驱动是不是正常启动
3. 远程桌面是否支持图形窗口
4. `show_debug_windows` 有没有被设成 `false`

---

## 8. Task2：颜色分割、轮廓筛选、找最大平面

### 8.1 运行命令

```bash
source /opt/ros/humble/setup.bash
source ~/exp1_ws/install/setup.bash
ros2 launch detection detect_cube.launch.py task_stage:=2
```

### 8.2 你应该看到什么

会弹出一个 `OpenCV` 窗口：

- 左边是原图叠加轮廓和中心点
- 右边是二值 `mask`

当前窗口名是：

- `task2_segmentation_debug`

### 8.3 Task2 在代码里做了什么

1. 把 `BGR` 图转成 `HSV`
2. 用 `cv2.inRange()` 做颜色阈值分割
3. 用连通域去掉小噪声
4. 用 `cv2.findContours()` 提轮廓
5. 用 `cv2.approxPolyDP()` 筛四边形
6. 选面积最大的平面
7. 取中心点作为吸取点候选

### 8.4 Task2 最先调哪些参数

看这个文件：

- `code/config/detect_cube_params.yaml`

最先要调的是：

- `hsv_lower_primary`
- `hsv_upper_primary`
- `hsv_lower_secondary`
- `hsv_upper_secondary`
- `min_component_area`
- `min_contour_area`

### 8.5 Task2 验收标准

- `mask` 里能明显分出目标物块
- 图上能画出目标平面的轮廓
- 能看到中心点
- 终端不持续报 `No valid cube plane found`

---

## 9. Task3：把平面投影到 3D，并用 Open3D 可视化

### 9.1 运行命令

```bash
source /opt/ros/humble/setup.bash
source ~/exp1_ws/install/setup.bash
ros2 launch detection detect_cube.launch.py task_stage:=3 visualize_open3d:=true
```

### 9.2 你应该看到什么

1. `OpenCV` 窗口继续显示分割结果
2. `Open3D` 窗口里出现绿色点云

这里的绿色点云就是：

- 只把当前选中的平面区域投影到 3D 后得到的平面点云

### 9.3 Task3 在代码里做了什么

1. 根据 `mask` 找到平面上的像素点
2. 读取这些像素的深度值
3. 利用 `fx, fy, cx, cy` 做反投影
4. 得到相机坐标系下的 3D 点
5. 用 `Open3D` 显示点云

### 9.4 Task3 最先调哪些参数

- `point_stride`
- `depth_scale`
- `min_depth_m`
- `max_depth_m`

### 9.5 Task3 验收标准

- 终端里能看到 `Task3 point cloud ready`
- `Open3D` 里确实出现一片平面点云
- 这片点云大致和物块实际表面一致

---

## 10. Task4：用 ICP 得到平面方向

### 10.1 运行命令

```bash
source /opt/ros/humble/setup.bash
source ~/exp1_ws/install/setup.bash
ros2 launch detection detect_cube.launch.py task_stage:=4 visualize_open3d:=true
```

### 10.2 你应该看到什么

1. `OpenCV` 窗口继续显示检测结果
2. `Open3D` 里会同时出现：
   - 绿色真实点云
   - 红色虚拟平面
3. 终端里会输出 `ICP fitness`

理想情况下，红色虚拟平面应该和绿色真实点云基本贴合。

### 10.3 Task4 在代码里做了什么

1. 先根据真实平面点云生成一个理想平面模板
2. 再调用 `registration_icp()` 配准
3. 从配准结果中取旋转部分
4. 把旋转的第三列作为平面法向参考

### 10.4 Task4 最先调哪些参数

- `plane_grid_resolution`
- `icp_max_correspondence_distance`
- `icp_max_iteration`

### 10.5 Task4 验收标准

- 终端出现 `Task4 ICP ready`
- `fitness` 不是特别差
- 红绿两个平面基本对齐

---

## 11. Task5：发布 `TF`

### 11.1 运行命令

```bash
source /opt/ros/humble/setup.bash
source ~/exp1_ws/install/setup.bash
ros2 launch detection detect_cube.launch.py task_stage:=5 visualize_open3d:=true
```

### 11.2 你应该看到什么

除了前面 Task4 的窗口和配准结果，还会额外发布：

- `child_frame_id = cube`

### 11.3 怎么检查 `TF`

终端检查：

```bash
source /opt/ros/humble/setup.bash
source ~/exp1_ws/install/setup.bash
ros2 run tf2_ros tf2_echo camera_color_optical_frame cube
```

如果能持续看到平移和旋转输出，说明 `TF` 在正常发布。

### 11.4 RViz 检查方法

1. 先运行 `rviz2`
2. 设置合适的 `Fixed Frame`
3. `Add` 一个 `TF`
4. 查看是否能看到 `cube` 坐标系

如果 `Fixed Frame` 和你当前相机 frame 不一致，可以先用：

```bash
ros2 topic echo /camera/camera/color/camera_info --once
```

查看实际 `frame_id`。

### 11.5 Task5 验收标准

- `cube` 这个 `TF` 能稳定发布
- 在 `RViz` 里能看到 `cube` 坐标系
- `cube` 的位置大致落在目标平面中心
- `cube` 的朝向大致垂直于目标平面

---

## 12. 常见问题

### 12.1 只想单独看 Task1，为什么后面任务还在跑

请确认命令里明确写了：

```bash
task_stage:=1
```

当前代码会按 `task_stage` 早停，不会继续执行后续任务。

### 12.2 `OpenCV` 窗口不弹出

先检查：

1. `show_debug_windows` 是否为 `true`
2. 当前 Ubuntu 是否有图形界面
3. 是否通过远程方式丢失了显示权限

如果只是想先验证逻辑，可以先跑：

```bash
ros2 launch detection detect_cube.launch.py task_stage:=1 show_debug_windows:=false
```

### 12.3 `Open3D` 窗口不弹出

先检查：

1. `visualize_open3d` 是否为 `true`
2. `open3d` 是否安装成功
3. 当前桌面环境是否允许图形窗口

### 12.4 一直提示 `No valid cube plane found`

优先检查：

1. 物块颜色是不是和当前 `HSV` 参数匹配
2. 光照是不是太强或太暗
3. `min_contour_area` 是否设得太大

### 12.5 点云太少或太散

优先检查：

1. 深度图有没有对齐到彩色图
2. `depth_scale` 是否正确
3. `point_stride` 是否过大
4. `min_depth_m` 和 `max_depth_m` 是否设得不合理

---

## 13. 课堂演示建议顺序

如果要在课上尽量稳地展示，建议按这个顺序：

1. 先跑 `Task1`，证明相机数据正常
2. 再跑 `Task2`，先把颜色阈值调通
3. 然后跑 `Task3`，确认点云生成没问题
4. 再跑 `Task4`，展示 `ICP`
5. 最后跑 `Task5`，在 `RViz` 里看 `TF`

这样出问题时也最容易定位。
