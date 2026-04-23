#!/usr/bin/env python3
import copy
import math

import cv2
import message_filters
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import TransformBroadcaster

try:
    import open3d as o3d
except ImportError:
    o3d = None


class CubeDetector(Node):
    def __init__(self):
        super().__init__("cube_detector")

        self.bridge = CvBridge()
        self.tf_broadcaster = TransformBroadcaster(self)
        self.camera_matrix = None
        self.camera_frame_from_info = ""
        self._last_log_time = {}

        self._declare_parameters()
        self._load_parameters()

        if self.task_stage >= 3 and o3d is None:
            raise ImportError(
                "open3d is required for Task3-Task5. Install it with: python3 -m pip install open3d"
            )

        self.camera_info_sub = self.create_subscription(
            CameraInfo,
            self.camera_info_topic,
            self.camera_info_callback,
            qos_profile_sensor_data,
        )
        self.rgb_sub = message_filters.Subscriber(
            self,
            Image,
            self.rgb_topic,
            qos_profile=qos_profile_sensor_data,
        )
        self.depth_sub = message_filters.Subscriber(
            self,
            Image,
            self.depth_topic,
            qos_profile=qos_profile_sensor_data,
        )
        self.sync = message_filters.ApproximateTimeSynchronizer(
            [self.rgb_sub, self.depth_sub],
            queue_size=10,
            slop=self.sync_slop,
        )
        self.sync.registerCallback(self.image_callback)

        self.o3d_vis = None
        self.real_cloud_vis = None
        self.virtual_cloud_vis = None
        if self.visualize_open3d and self.task_stage >= 3:
            self._init_open3d_visualizer()

        self.get_logger().info(
            f"Cube detector node started. Current task_stage={self.task_stage}."
        )

    def _declare_parameters(self):
        self.declare_parameter("rgb_topic", "/camera/camera/color/image_raw")
        self.declare_parameter(
            "depth_topic", "/camera/camera/aligned_depth_to_color/image_raw"
        )
        self.declare_parameter(
            "camera_info_topic", "/camera/camera/color/camera_info"
        )
        self.declare_parameter("camera_frame", "")
        self.declare_parameter("cube_frame", "cube")
        self.declare_parameter("sync_slop", 0.08)
        self.declare_parameter("task_stage", 5)

        self.declare_parameter("use_secondary_hsv_range", True)
        self.declare_parameter("hsv_lower_primary", [0, 120, 70])
        self.declare_parameter("hsv_upper_primary", [10, 255, 255])
        self.declare_parameter("hsv_lower_secondary", [160, 120, 70])
        self.declare_parameter("hsv_upper_secondary", [179, 255, 255])

        self.declare_parameter("min_component_area", 600)
        self.declare_parameter("min_contour_area", 1500.0)
        self.declare_parameter("approx_epsilon_ratio", 0.02)
        self.declare_parameter("morph_open_kernel", 5)
        self.declare_parameter("morph_close_kernel", 7)

        self.declare_parameter("point_stride", 4)
        self.declare_parameter("depth_scale", 0.001)
        self.declare_parameter("min_depth_m", 0.08)
        self.declare_parameter("max_depth_m", 1.50)

        self.declare_parameter("plane_grid_resolution", 30)
        self.declare_parameter("icp_max_correspondence_distance", 0.02)
        self.declare_parameter("icp_max_iteration", 80)

        self.declare_parameter("show_debug_windows", True)
        self.declare_parameter("visualize_open3d", True)

    def _load_parameters(self):
        self.rgb_topic = self.get_parameter("rgb_topic").value
        self.depth_topic = self.get_parameter("depth_topic").value
        self.camera_info_topic = self.get_parameter("camera_info_topic").value
        self.camera_frame = self.get_parameter("camera_frame").value
        self.cube_frame = self.get_parameter("cube_frame").value
        self.sync_slop = float(self.get_parameter("sync_slop").value)
        self.task_stage = int(self.get_parameter("task_stage").value)
        self.task_stage = int(np.clip(self.task_stage, 1, 5))

        self.use_secondary_hsv_range = bool(
            self.get_parameter("use_secondary_hsv_range").value
        )
        self.hsv_lower_primary = np.array(
            self.get_parameter("hsv_lower_primary").value, dtype=np.uint8
        )
        self.hsv_upper_primary = np.array(
            self.get_parameter("hsv_upper_primary").value, dtype=np.uint8
        )
        self.hsv_lower_secondary = np.array(
            self.get_parameter("hsv_lower_secondary").value, dtype=np.uint8
        )
        self.hsv_upper_secondary = np.array(
            self.get_parameter("hsv_upper_secondary").value, dtype=np.uint8
        )

        self.min_component_area = int(self.get_parameter("min_component_area").value)
        self.min_contour_area = float(self.get_parameter("min_contour_area").value)
        self.approx_epsilon_ratio = float(
            self.get_parameter("approx_epsilon_ratio").value
        )
        self.morph_open_kernel = int(self.get_parameter("morph_open_kernel").value)
        self.morph_close_kernel = int(self.get_parameter("morph_close_kernel").value)

        self.point_stride = max(1, int(self.get_parameter("point_stride").value))
        self.depth_scale = float(self.get_parameter("depth_scale").value)
        self.min_depth_m = float(self.get_parameter("min_depth_m").value)
        self.max_depth_m = float(self.get_parameter("max_depth_m").value)

        self.plane_grid_resolution = max(
            4, int(self.get_parameter("plane_grid_resolution").value)
        )
        self.icp_max_corr_dist = float(
            self.get_parameter("icp_max_correspondence_distance").value
        )
        self.icp_max_iteration = int(self.get_parameter("icp_max_iteration").value)

        self.show_debug_windows = bool(
            self.get_parameter("show_debug_windows").value
        )
        self.visualize_open3d = bool(self.get_parameter("visualize_open3d").value)

    def _init_open3d_visualizer(self):
        try:
            self.o3d_vis = o3d.visualization.Visualizer()
            self.o3d_vis.create_window(
                window_name="exp4_cube_plane",
                width=960,
                height=720,
            )
            self.real_cloud_vis = o3d.geometry.PointCloud()
            self.virtual_cloud_vis = o3d.geometry.PointCloud()
            self.o3d_vis.add_geometry(self.real_cloud_vis)
            self.o3d_vis.add_geometry(self.virtual_cloud_vis)
        except Exception as exc:
            self.visualize_open3d = False
            self.get_logger().warning(
                f"Failed to create Open3D window. Disable visualize_open3d to silence this warning. Error: {exc}"
            )

    def camera_info_callback(self, msg):
        self.camera_matrix = np.array(msg.k, dtype=np.float64).reshape(3, 3)
        self.camera_frame_from_info = msg.header.frame_id
        self.log_throttled("camera_info", "info", "Camera intrinsics received.", 5.0)

    def image_callback(self, rgb_msg, depth_msg):
        try:
            color_image = self.bridge.imgmsg_to_cv2(rgb_msg, desired_encoding="bgr8")
            depth_image = self.bridge.imgmsg_to_cv2(
                depth_msg, desired_encoding="passthrough"
            )
        except Exception as exc:
            self.log_throttled(
                "cv_bridge_error",
                "error",
                f"Failed to convert incoming images: {exc}",
                2.0,
            )
            return

        if depth_image.ndim == 3:
            depth_image = depth_image[:, :, 0]

        if self.task_stage == 1:
            self.show_task1_debug(color_image, depth_image)
            if self.camera_matrix is None:
                self.log_throttled(
                    "camera_missing_task1",
                    "warning",
                    "Task1 is visualizing images, but camera_info has not arrived yet.",
                    2.0,
                )
            return

        if self.camera_matrix is None:
            self.log_throttled(
                "camera_missing",
                "warning",
                "Waiting for camera intrinsics from camera_info.",
                2.0,
            )
            return

        mask = self.segment_cube(color_image)
        polygon, center_uv, contour_area = self.find_best_plane(mask)
        task2_overlay = self.draw_task2_overlay(
            color_image.copy(), polygon, center_uv, contour_area
        )

        if polygon is None or center_uv is None:
            self.log_throttled(
                "no_plane",
                "warning",
                "No valid cube plane found. Adjust HSV thresholds or min_contour_area.",
                2.0,
            )
            self.show_debug(
                task2_overlay, mask, window_name="task2_segmentation_debug"
            )
            return

        plane_mask = np.zeros_like(mask)
        cv2.fillPoly(plane_mask, [polygon], 255)
        plane_mask = cv2.bitwise_and(plane_mask, mask)

        if self.task_stage == 2:
            self.show_debug(
                task2_overlay, plane_mask, window_name="task2_segmentation_debug"
            )
            return

        real_points = self.mask_to_points(plane_mask, depth_image)
        if real_points.shape[0] < 30:
            self.log_throttled(
                "too_few_points",
                "warning",
                "Plane mask produced too few valid depth points.",
                2.0,
            )
            self.show_debug(
                task2_overlay, plane_mask, window_name="task3_pointcloud_debug"
            )
            return

        center_depth = self.lookup_depth(depth_image, center_uv, plane_mask)
        if center_depth is not None:
            center_point = self.project_pixel_to_3d(
                center_uv[0], center_uv[1], center_depth
            )
        else:
            center_point = real_points.mean(axis=0)
            self.log_throttled(
                "center_depth_missing",
                "warning",
                "Center depth is invalid. Falling back to plane centroid.",
                2.0,
            )

        real_cloud = self.points_to_cloud(real_points, [0.1, 0.8, 0.2])
        task3_overlay = self.draw_task3_overlay(
            task2_overlay.copy(), real_points, center_point
        )

        if self.task_stage == 3:
            self.show_debug(
                task3_overlay, plane_mask, window_name="task3_pointcloud_debug"
            )
            if self.visualize_open3d and self.o3d_vis is not None:
                self.update_open3d(real_cloud, None)
            self.log_throttled(
                "task3_points",
                "info",
                f"Task3 point cloud ready. Valid points={real_points.shape[0]}",
                2.0,
            )
            return

        source_cloud, init_transform = self.build_virtual_plane(real_points)
        icp_result = self.run_icp(source_cloud, real_cloud, init_transform)
        rotation = icp_result.transformation[:3, :3]
        if np.dot(rotation[:, 2], center_point) > 0.0:
            rotation = rotation @ np.diag([1.0, -1.0, -1.0])
        normal = rotation[:, 2]

        overlay = self.draw_overlay(
            task3_overlay,
            polygon,
            center_uv,
            center_point,
            normal,
            contour_area,
            icp_result.fitness,
        )
        self.show_debug(overlay, plane_mask)

        if self.visualize_open3d and self.o3d_vis is not None:
            aligned_virtual = copy.deepcopy(source_cloud)
            aligned_virtual.transform(icp_result.transformation)
            self.update_open3d(real_cloud, aligned_virtual)

        if self.task_stage == 4:
            self.show_debug(overlay, plane_mask, window_name="task4_icp_debug")
            self.log_throttled(
                "task4_icp",
                "info",
                f"Task4 ICP ready. fitness={icp_result.fitness:.3f}",
                2.0,
            )
            return

        frame_id = (
            self.camera_frame or self.camera_frame_from_info or rgb_msg.header.frame_id
        )
        self.publish_cube_tf(center_point, rotation, rgb_msg.header.stamp, frame_id)
        self.show_debug(overlay, plane_mask, window_name="task5_tf_debug")

    def segment_cube(self, color_image):
        hsv = cv2.cvtColor(color_image, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, self.hsv_lower_primary, self.hsv_upper_primary)
        if self.use_secondary_hsv_range:
            secondary = cv2.inRange(
                hsv, self.hsv_lower_secondary, self.hsv_upper_secondary
            )
            mask = cv2.bitwise_or(mask, secondary)

        if self.morph_open_kernel > 1:
            kernel = np.ones(
                (self.morph_open_kernel, self.morph_open_kernel), dtype=np.uint8
            )
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        if self.morph_close_kernel > 1:
            kernel = np.ones(
                (self.morph_close_kernel, self.morph_close_kernel), dtype=np.uint8
            )
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

        return self.remove_small_components(mask, self.min_component_area)

    def remove_small_components(self, mask, min_area):
        num_labels, labels, stats, _ = cv2.connectedComponentsWithStats(mask, 8)
        cleaned = np.zeros_like(mask)
        for label in range(1, num_labels):
            if stats[label, cv2.CC_STAT_AREA] >= min_area:
                cleaned[labels == label] = 255
        return cleaned

    def draw_task2_overlay(self, image, polygon, center_uv, contour_area):
        if polygon is None or center_uv is None:
            cv2.putText(
                image,
                "Task2: no valid plane found",
                (10, 30),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.7,
                (0, 0, 255),
                2,
                cv2.LINE_AA,
            )
            return image

        cv2.drawContours(image, [polygon], -1, (0, 255, 0), 2)
        cv2.circle(image, center_uv, 5, (0, 0, 255), -1)
        cv2.putText(
            image,
            f"Task2 area: {contour_area:.0f}",
            (10, 30),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.7,
            (0, 255, 255),
            2,
            cv2.LINE_AA,
        )
        cv2.putText(
            image,
            f"center pixel: ({center_uv[0]}, {center_uv[1]})",
            (10, 58),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.7,
            (0, 255, 255),
            2,
            cv2.LINE_AA,
        )
        return image

    def find_best_plane(self, mask):
        contours_result = cv2.findContours(
            mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
        )
        contours = contours_result[0] if len(contours_result) == 2 else contours_result[1]

        best_polygon = None
        best_center = None
        best_area = 0.0
        fallback_contour = None
        fallback_area = 0.0

        for contour in contours:
            area = cv2.contourArea(contour)
            if area < self.min_contour_area:
                continue
            if area > fallback_area:
                fallback_area = area
                fallback_contour = contour

            perimeter = cv2.arcLength(contour, True)
            epsilon = self.approx_epsilon_ratio * perimeter
            approx = cv2.approxPolyDP(contour, epsilon, True)
            if len(approx) != 4 or not cv2.isContourConvex(approx):
                continue

            moments = cv2.moments(approx)
            if abs(moments["m00"]) < 1e-6:
                continue

            center = (
                int(moments["m10"] / moments["m00"]),
                int(moments["m01"] / moments["m00"]),
            )
            if area > best_area:
                best_area = area
                best_polygon = approx
                best_center = center

        if best_polygon is not None:
            return best_polygon, best_center, best_area

        if fallback_contour is None:
            return None, None, 0.0

        rect = cv2.minAreaRect(fallback_contour)
        box = cv2.boxPoints(rect).astype(np.int32).reshape(-1, 1, 2)
        center = (int(rect[0][0]), int(rect[0][1]))
        return box, center, fallback_area

    def mask_to_points(self, mask, depth_image):
        rows, cols = np.where(mask > 0)
        if rows.size == 0:
            return np.empty((0, 3), dtype=np.float64)

        sample_indices = np.arange(0, rows.size, self.point_stride)
        rows = rows[sample_indices]
        cols = cols[sample_indices]
        depth_values = self.depth_to_meters(depth_image[rows, cols])

        valid = np.isfinite(depth_values)
        valid &= depth_values > self.min_depth_m
        valid &= depth_values < self.max_depth_m
        if not np.any(valid):
            return np.empty((0, 3), dtype=np.float64)

        rows = rows[valid].astype(np.float64)
        cols = cols[valid].astype(np.float64)
        depth_values = depth_values[valid].astype(np.float64)

        fx = self.camera_matrix[0, 0]
        fy = self.camera_matrix[1, 1]
        cx = self.camera_matrix[0, 2]
        cy = self.camera_matrix[1, 2]

        x = (cols - cx) * depth_values / fx
        y = (rows - cy) * depth_values / fy
        z = depth_values
        return np.column_stack((x, y, z))

    def depth_to_meters(self, depth_values):
        depth_array = np.asarray(depth_values)
        if depth_array.dtype == np.uint16:
            return depth_array.astype(np.float32) * self.depth_scale
        return depth_array.astype(np.float32)

    def lookup_depth(self, depth_image, center_uv, preferred_mask=None, max_radius=6):
        u, v = int(center_uv[0]), int(center_uv[1])
        height, width = depth_image.shape[:2]

        for radius in range(max_radius + 1):
            u_min = max(u - radius, 0)
            u_max = min(u + radius + 1, width)
            v_min = max(v - radius, 0)
            v_max = min(v + radius + 1, height)

            depth_patch = depth_image[v_min:v_max, u_min:u_max]
            if preferred_mask is None:
                valid_mask = np.ones(depth_patch.shape, dtype=bool)
            else:
                valid_mask = preferred_mask[v_min:v_max, u_min:u_max] > 0

            depth_values = self.depth_to_meters(depth_patch[valid_mask])
            valid = np.isfinite(depth_values)
            valid &= depth_values > self.min_depth_m
            valid &= depth_values < self.max_depth_m
            if np.any(valid):
                return float(np.median(depth_values[valid]))

        return None

    def project_pixel_to_3d(self, u, v, depth_m):
        fx = self.camera_matrix[0, 0]
        fy = self.camera_matrix[1, 1]
        cx = self.camera_matrix[0, 2]
        cy = self.camera_matrix[1, 2]

        x = (float(u) - cx) * depth_m / fx
        y = (float(v) - cy) * depth_m / fy
        z = depth_m
        return np.array([x, y, z], dtype=np.float64)

    def draw_task3_overlay(self, image, real_points, center_point):
        point_count = int(real_points.shape[0])
        text_lines = [
            f"Task3 points: {point_count}",
            f"center(m): [{center_point[0]:.3f}, {center_point[1]:.3f}, {center_point[2]:.3f}]",
        ]
        for index, text in enumerate(text_lines):
            cv2.putText(
                image,
                text,
                (10, 86 + index * 28),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.65,
                (255, 255, 0),
                2,
                cv2.LINE_AA,
            )
        return image

    def build_virtual_plane(self, real_points):
        centroid = real_points.mean(axis=0)
        centered = real_points - centroid
        _, _, vh = np.linalg.svd(centered, full_matrices=False)
        rotation = vh.T

        if np.linalg.det(rotation) < 0.0:
            rotation[:, 2] *= -1.0
        if np.dot(rotation[:, 2], centroid) > 0.0:
            rotation[:, 1] *= -1.0
            rotation[:, 2] *= -1.0

        local_points = centered @ rotation
        width = max(
            1e-3, float(local_points[:, 0].max() - local_points[:, 0].min())
        )
        height = max(
            1e-3, float(local_points[:, 1].max() - local_points[:, 1].min())
        )

        grid_x = self.plane_grid_resolution
        grid_y = max(4, int(round(grid_x * height / width)))
        xs = np.linspace(-0.5 * width, 0.5 * width, grid_x)
        ys = np.linspace(-0.5 * height, 0.5 * height, grid_y)
        xv, yv = np.meshgrid(xs, ys)
        plane_points = np.column_stack(
            (xv.reshape(-1), yv.reshape(-1), np.zeros(xv.size, dtype=np.float64))
        )

        source_cloud = self.points_to_cloud(plane_points, [0.9, 0.2, 0.2])
        init_transform = np.eye(4, dtype=np.float64)
        init_transform[:3, :3] = rotation
        init_transform[:3, 3] = centroid
        return source_cloud, init_transform

    def run_icp(self, source_cloud, target_cloud, init_transform):
        return o3d.pipelines.registration.registration_icp(
            source_cloud,
            target_cloud,
            self.icp_max_corr_dist,
            init_transform,
            o3d.pipelines.registration.TransformationEstimationPointToPoint(),
            o3d.pipelines.registration.ICPConvergenceCriteria(
                max_iteration=self.icp_max_iteration
            ),
        )

    def points_to_cloud(self, points, color):
        cloud = o3d.geometry.PointCloud()
        cloud.points = o3d.utility.Vector3dVector(np.asarray(points, dtype=np.float64))
        cloud.paint_uniform_color(color)
        return cloud

    def publish_cube_tf(self, center_point, rotation, stamp, frame_id):
        qx, qy, qz, qw = self.rotation_matrix_to_quaternion(rotation)

        transform = TransformStamped()
        transform.header.stamp = stamp
        transform.header.frame_id = frame_id
        transform.child_frame_id = self.cube_frame
        transform.transform.translation.x = float(center_point[0])
        transform.transform.translation.y = float(center_point[1])
        transform.transform.translation.z = float(center_point[2])
        transform.transform.rotation.x = qx
        transform.transform.rotation.y = qy
        transform.transform.rotation.z = qz
        transform.transform.rotation.w = qw
        self.tf_broadcaster.sendTransform(transform)

    def rotation_matrix_to_quaternion(self, rotation):
        trace = rotation[0, 0] + rotation[1, 1] + rotation[2, 2]
        if trace > 0.0:
            s = math.sqrt(trace + 1.0) * 2.0
            qw = 0.25 * s
            qx = (rotation[2, 1] - rotation[1, 2]) / s
            qy = (rotation[0, 2] - rotation[2, 0]) / s
            qz = (rotation[1, 0] - rotation[0, 1]) / s
        elif rotation[0, 0] > rotation[1, 1] and rotation[0, 0] > rotation[2, 2]:
            s = math.sqrt(1.0 + rotation[0, 0] - rotation[1, 1] - rotation[2, 2]) * 2.0
            qw = (rotation[2, 1] - rotation[1, 2]) / s
            qx = 0.25 * s
            qy = (rotation[0, 1] + rotation[1, 0]) / s
            qz = (rotation[0, 2] + rotation[2, 0]) / s
        elif rotation[1, 1] > rotation[2, 2]:
            s = math.sqrt(1.0 + rotation[1, 1] - rotation[0, 0] - rotation[2, 2]) * 2.0
            qw = (rotation[0, 2] - rotation[2, 0]) / s
            qx = (rotation[0, 1] + rotation[1, 0]) / s
            qy = 0.25 * s
            qz = (rotation[1, 2] + rotation[2, 1]) / s
        else:
            s = math.sqrt(1.0 + rotation[2, 2] - rotation[0, 0] - rotation[1, 1]) * 2.0
            qw = (rotation[1, 0] - rotation[0, 1]) / s
            qx = (rotation[0, 2] + rotation[2, 0]) / s
            qy = (rotation[1, 2] + rotation[2, 1]) / s
            qz = 0.25 * s

        quat = np.array([qx, qy, qz, qw], dtype=np.float64)
        quat /= np.linalg.norm(quat)
        return tuple(quat.tolist())

    def draw_overlay(
        self, image, polygon, center_uv, center_point, normal, contour_area, icp_fitness
    ):
        cv2.drawContours(image, [polygon], -1, (0, 255, 0), 2)
        cv2.circle(image, center_uv, 5, (0, 0, 255), -1)

        text_lines = [
            f"area: {contour_area:.0f}",
            f"center(m): [{center_point[0]:.3f}, {center_point[1]:.3f}, {center_point[2]:.3f}]",
            f"normal: [{normal[0]:.3f}, {normal[1]:.3f}, {normal[2]:.3f}]",
            f"icp fitness: {icp_fitness:.3f}",
        ]
        for index, text in enumerate(text_lines):
            cv2.putText(
                image,
                text,
                (10, 30 + index * 26),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.65,
                (0, 255, 255),
                2,
                cv2.LINE_AA,
            )
        return image

    def create_depth_visualization(self, depth_image):
        depth_m = self.depth_to_meters(depth_image)
        valid = np.isfinite(depth_m)
        valid &= depth_m > self.min_depth_m
        valid &= depth_m < self.max_depth_m

        depth_norm = np.zeros(depth_m.shape, dtype=np.uint8)
        if np.any(valid):
            min_depth = float(np.min(depth_m[valid]))
            max_depth = float(np.max(depth_m[valid]))
            if max_depth - min_depth < 1e-6:
                max_depth = min_depth + 1e-6
            depth_norm[valid] = np.clip(
                255.0 * (depth_m[valid] - min_depth) / (max_depth - min_depth),
                0.0,
                255.0,
            ).astype(np.uint8)

        depth_vis = cv2.applyColorMap(depth_norm, cv2.COLORMAP_JET)
        depth_vis[~valid] = 0
        return depth_vis

    def show_task1_debug(self, color_image, depth_image):
        if not self.show_debug_windows:
            return

        depth_vis = self.create_depth_visualization(depth_image)
        rgb_label = color_image.copy()
        depth_label = depth_vis.copy()
        cv2.putText(
            rgb_label,
            "Task1 RGB image",
            (10, 30),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.75,
            (0, 255, 255),
            2,
            cv2.LINE_AA,
        )
        cv2.putText(
            depth_label,
            "Task1 depth visualization",
            (10, 30),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.75,
            (255, 255, 255),
            2,
            cv2.LINE_AA,
        )
        combined = np.hstack((rgb_label, depth_label))
        cv2.imshow("task1_rgb_depth_debug", combined)
        cv2.waitKey(1)

    def show_debug(self, color_image, mask, window_name="cube_detector_debug"):
        if not self.show_debug_windows:
            return

        mask_bgr = cv2.cvtColor(mask, cv2.COLOR_GRAY2BGR)
        combined = np.hstack((color_image, mask_bgr))
        cv2.imshow(window_name, combined)
        cv2.waitKey(1)

    def update_open3d(self, real_cloud, virtual_cloud=None):
        self.real_cloud_vis.points = real_cloud.points
        self.real_cloud_vis.colors = real_cloud.colors
        if virtual_cloud is None:
            self.virtual_cloud_vis.points = o3d.utility.Vector3dVector(
                np.empty((0, 3), dtype=np.float64)
            )
            self.virtual_cloud_vis.colors = o3d.utility.Vector3dVector(
                np.empty((0, 3), dtype=np.float64)
            )
        else:
            self.virtual_cloud_vis.points = virtual_cloud.points
            self.virtual_cloud_vis.colors = virtual_cloud.colors
        self.o3d_vis.update_geometry(self.real_cloud_vis)
        self.o3d_vis.update_geometry(self.virtual_cloud_vis)
        self.o3d_vis.poll_events()
        self.o3d_vis.update_renderer()

    def log_throttled(self, key, level, message, period_sec):
        now_sec = self.get_clock().now().nanoseconds * 1e-9
        last_sec = self._last_log_time.get(key, -1e9)
        if now_sec - last_sec < period_sec:
            return
        self._last_log_time[key] = now_sec
        getattr(self.get_logger(), level)(message)

    def destroy_node(self):
        if self.show_debug_windows:
            cv2.destroyAllWindows()
        if self.o3d_vis is not None:
            self.o3d_vis.destroy_window()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = CubeDetector()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
