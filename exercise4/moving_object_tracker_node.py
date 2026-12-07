"""Track moving colored objects from RGB, aligned depth, and CameraInfo topics."""

import importlib

import cv2
import message_filters
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import Point
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from std_msgs.msg import Header
from visualization_msgs.msg import Marker, MarkerArray

from .geometry import cloud_message, project_depth

BOX_EDGES = (
    (0, 1), (1, 3), (3, 2), (2, 0),
    (4, 5), (5, 7), (7, 6), (6, 4),
    (0, 4), (1, 5), (2, 6), (3, 7),
)
LIME_BGR = (0, 255, 0)
LIME_RGBA = (0.0, 1.0, 0.0, 1.0)


class MovingObjectTracker(Node):
    def __init__(self):
        super().__init__("moving_object_tracker")

        self.declare_parameter("algorithm_module", "workspace.scan_algorithms")
        self.declare_parameter("color_topic", "/camera/camera/color/image_raw")
        self.declare_parameter("depth_topic", "/camera/camera/aligned_depth_to_color/image_raw")
        self.declare_parameter("camera_info_topic", "/camera/camera/color/camera_info")
        self.declare_parameter("scene_stride", 8)
        self.declare_parameter("mask_stride", 2)
        self.declare_parameter("max_depth", float("inf"))
        self.declare_parameter("depth_scale", 0.001)
        self.declare_parameter("min_saturation", 80)
        self.declare_parameter("min_value", 35)
        self.declare_parameter("morph_kernel", 5)
        self.declare_parameter("min_area", 300)
        self.declare_parameter("track_distance", 0.25)
        self.declare_parameter("max_missed_frames", 15)
        self.declare_parameter("fallback_depth_m", 1.0)

        self.algorithm_module_name = str(self.get_parameter("algorithm_module").value)
        self.algorithms = importlib.import_module(self.algorithm_module_name)
        required = (
            "make_colored_mask",
            "clean_colored_mask",
            "extract_colored_components",
            "associate_detections",
        )
        if not getattr(self.algorithms, "IMPLEMENTED", False) or not all(
            callable(getattr(self.algorithms, name, None)) for name in required
        ):
            raise RuntimeError(
                f"Algorithm module {self.algorithm_module_name!r} is missing required functions."
            )

        self.scene_stride = max(1, int(self.get_parameter("scene_stride").value))
        self.mask_stride = max(1, int(self.get_parameter("mask_stride").value))
        self.max_depth = float(self.get_parameter("max_depth").value)
        self.depth_scale = float(self.get_parameter("depth_scale").value)
        self.min_saturation = int(self.get_parameter("min_saturation").value)
        self.min_value = int(self.get_parameter("min_value").value)
        self.morph_kernel = max(1, int(self.get_parameter("morph_kernel").value))
        if self.morph_kernel % 2 == 0:
            self.morph_kernel += 1
        self.min_area = max(1, int(self.get_parameter("min_area").value))
        self.track_distance = float(self.get_parameter("track_distance").value)
        self.max_missed_frames = max(0, int(self.get_parameter("max_missed_frames").value))
        self.fallback_depth_m = float(self.get_parameter("fallback_depth_m").value)

        self.bridge = CvBridge()
        self.intrinsics = None
        self.tracks = {}
        self.next_track_id = 0

        color_topic = str(self.get_parameter("color_topic").value)
        depth_topic = str(self.get_parameter("depth_topic").value)
        info_topic = str(self.get_parameter("camera_info_topic").value)

        self.info_sub = self.create_subscription(
            CameraInfo, info_topic, self.camera_info_callback, qos_profile_sensor_data
        )
        self.color_sub = message_filters.Subscriber(
            self, Image, color_topic, qos_profile=qos_profile_sensor_data
        )
        self.depth_sub = message_filters.Subscriber(
            self, Image, depth_topic, qos_profile=qos_profile_sensor_data
        )
        self.sync = message_filters.ApproximateTimeSynchronizer(
            [self.color_sub, self.depth_sub], queue_size=20, slop=0.1
        )
        self.sync.registerCallback(self.rgbd_callback)

        self.overlay_pub = self.create_publisher(Image, "~/overlay_image", 2)
        self.scene_cloud_pub = self.create_publisher(PointCloud2, "~/scene_cloud", 2)
        self.mask_cloud_pub = self.create_publisher(PointCloud2, "~/masked_cloud", 2)
        self.marker_pub = self.create_publisher(MarkerArray, "~/markers", 2)

        self.get_logger().info(
            f"Listening to RGB={color_topic}, depth={depth_topic}, info={info_topic} "
            f"using {self.algorithm_module_name}"
        )

    def camera_info_callback(self, msg: CameraInfo):
        if len(msg.k) != 9 or msg.k[0] == 0.0 or msg.k[4] == 0.0:
            return
        self.intrinsics = {
            "fx": float(msg.k[0]),
            "fy": float(msg.k[4]),
            "cx": float(msg.k[2]),
            "cy": float(msg.k[5]),
            "frame_id": str(msg.header.frame_id or "camera_color_optical_frame"),
        }

    def _fallback_depth_m(self, depth, mask):
        fg = (mask > 0).astype(np.uint8)
        ring = (cv2.dilate(fg, np.ones((21, 21), np.uint8), iterations=1) > 0) & (fg == 0)
        if np.any(ring):
            d_ring = depth[ring].astype(np.float32) * self.depth_scale
            valid = d_ring[(d_ring > 0.0) & (d_ring <= self.max_depth)]
            if valid.size > 0:
                return float(np.median(valid))
        return self.fallback_depth_m

    def build_detection(self, color, depth, mask):
        pixels = color[mask > 0]
        if pixels.size == 0:
            return None
        median_bgr = np.median(pixels, axis=0).astype(np.uint8)
        rgba = (
            float(median_bgr[2]) / 255.0,
            float(median_bgr[1]) / 255.0,
            float(median_bgr[0]) / 255.0,
            1.0,
        )

        xyz, u_pixels, v_pixels = project_depth(
            depth,
            self.intrinsics["fx"],
            self.intrinsics["fy"],
            self.intrinsics["cx"],
            self.intrinsics["cy"],
            self.depth_scale,
            stride=self.mask_stride,
            mask=mask,
            max_depth=self.max_depth,
        )
        if len(xyz) > 0:
            rgb = color[v_pixels, u_pixels, ::-1]
            center = np.median(xyz, axis=0).astype(np.float32)
            minimum = np.percentile(xyz, 5, axis=0).astype(np.float32)
            maximum = np.percentile(xyz, 95, axis=0).astype(np.float32)
            return {
                "mask": mask,
                "xyz": xyz.astype(np.float32),
                "rgb": rgb,
                "center": center,
                "minimum": minimum,
                "maximum": maximum,
                "bgr": tuple(int(v) for v in median_bgr),
                "rgba": rgba,
            }

        ys, xs = np.nonzero(mask > 0)
        z_m = self._fallback_depth_m(depth, mask)
        x_m = (float(np.mean(xs)) - self.intrinsics["cx"]) * z_m / self.intrinsics["fx"]
        y_m = (float(np.mean(ys)) - self.intrinsics["cy"]) * z_m / self.intrinsics["fy"]
        center = np.array([x_m, y_m, z_m], dtype=np.float32)
        half = 0.035
        return {
            "mask": mask,
            "xyz": np.empty((0, 3), dtype=np.float32),
            "rgb": np.empty((0, 3), dtype=np.uint8),
            "center": center,
            "minimum": center - half,
            "maximum": center + half,
            "bgr": tuple(int(v) for v in median_bgr),
            "rgba": rgba,
        }

    def update_tracks(self, detections):
        previous = {tid: track["center"] for tid, track in self.tracks.items()}
        centers = [det["center"] for det in detections]
        assignments = self.algorithms.associate_detections(
            previous, centers, self.track_distance
        )

        matched_ids = set()
        for det, track_id in zip(detections, assignments):
            if track_id is None:
                track_id = self.next_track_id
                self.next_track_id += 1
                self.tracks[track_id] = {
                    "center": det["center"],
                    "trail": [],
                    "rgba": det["rgba"],
                    "missed": 0,
                }
            track = self.tracks[track_id]
            track["center"] = det["center"]
            track["rgba"] = det["rgba"]
            track["trail"].append(det["center"])
            track["trail"] = track["trail"][-80:]
            track["missed"] = 0
            matched_ids.add(track_id)
            det["track_id"] = track_id

        stale_ids = []
        for tid, track in self.tracks.items():
            if tid not in matched_ids:
                track["missed"] += 1
                if track["missed"] > self.max_missed_frames:
                    stale_ids.append(tid)
        for tid in stale_ids:
            del self.tracks[tid]

    def rgbd_callback(self, color_msg: Image, depth_msg: Image):
        if self.intrinsics is None:
            return

        color = self.bridge.imgmsg_to_cv2(color_msg, desired_encoding="bgr8")
        depth = self.bridge.imgmsg_to_cv2(depth_msg, desired_encoding="passthrough")

        raw_mask = self.algorithms.make_colored_mask(
            color, self.min_saturation, self.min_value
        )
        clean_mask = self.algorithms.clean_colored_mask(raw_mask, self.morph_kernel)
        component_masks = self.algorithms.extract_colored_components(
            clean_mask, self.min_area
        )

        detections = [
            det for mask in component_masks
            if (det := self.build_detection(color, depth, mask)) is not None
        ]
        self.update_tracks(detections)

        header = Header(stamp=color_msg.header.stamp, frame_id=self.intrinsics["frame_id"])

        scene_xyz, scene_u, scene_v = project_depth(
            depth,
            self.intrinsics["fx"],
            self.intrinsics["fy"],
            self.intrinsics["cx"],
            self.intrinsics["cy"],
            self.depth_scale,
            stride=self.scene_stride,
            max_depth=self.max_depth,
        )
        scene_rgb = color[scene_v, scene_u, ::-1]
        self.scene_cloud_pub.publish(cloud_message(header, scene_xyz, scene_rgb))

        non_empty = [(d["xyz"], d["rgb"]) for d in detections if len(d["xyz"]) > 0]
        if non_empty:
            obj_xyz = np.concatenate([xyz for xyz, _ in non_empty], axis=0)
            obj_rgb = np.concatenate([rgb for _, rgb in non_empty], axis=0)
        else:
            obj_xyz = np.empty((0, 3), dtype=np.float32)
            obj_rgb = np.empty((0, 3), dtype=np.uint8)
        self.mask_cloud_pub.publish(cloud_message(header, obj_xyz, obj_rgb))

        overlay = color.copy()
        tint = color.copy()
        for det in detections:
            tint[det["mask"] > 0] = det["bgr"]
        overlay = cv2.addWeighted(overlay, 0.68, tint, 0.32, 0)

        for det in detections:
            x, y, w, h = cv2.boundingRect(det["mask"])
            cv2.rectangle(overlay, (x, y), (x + w - 1, y + h - 1), LIME_BGR, 2)
            label = f"ID {det['track_id']}"
            label_y = y - 6 if y >= 18 else y + 16
            cv2.putText(
                overlay, label, (x + 2, label_y), cv2.FONT_HERSHEY_SIMPLEX,
                0.5, (0, 0, 0), 3, cv2.LINE_AA,
            )
            cv2.putText(
                overlay, label, (x + 2, label_y), cv2.FONT_HERSHEY_SIMPLEX,
                0.5, LIME_BGR, 1, cv2.LINE_AA,
            )

        overlay_msg = self.bridge.cv2_to_imgmsg(overlay, encoding="bgr8")
        overlay_msg.header = header
        self.overlay_pub.publish(overlay_msg)
        self.marker_pub.publish(self.make_markers(header, detections))

    @staticmethod
    def point(values):
        return Point(x=float(values[0]), y=float(values[1]), z=float(values[2]))

    def make_markers(self, header, detections):
        markers = [Marker(header=header, action=Marker.DELETEALL)]

        for track_id, track in self.tracks.items():
            if len(track["trail"]) >= 2:
                trail_marker = Marker(
                    header=header,
                    ns="object_tracks",
                    id=track_id,
                    type=Marker.LINE_STRIP,
                    action=Marker.ADD,
                )
                trail_marker.scale.x = 0.004
                trail_marker.color.r, trail_marker.color.g, trail_marker.color.b, trail_marker.color.a = track["rgba"]
                trail_marker.points = [self.point(p) for p in track["trail"]]
                markers.append(trail_marker)

        for det in detections:
            track_id = det["track_id"]
            minimum, maximum = det["minimum"], det["maximum"]
            corners = np.asarray([
                [x, y, z]
                for z in (minimum[2], maximum[2])
                for y in (minimum[1], maximum[1])
                for x in (minimum[0], maximum[0])
            ])
            box = Marker(
                header=header,
                ns="object_boxes",
                id=track_id,
                type=Marker.LINE_LIST,
                action=Marker.ADD,
            )
            box.scale.x = 0.002
            box.color.r, box.color.g, box.color.b, box.color.a = LIME_RGBA
            box.points = [self.point(corners[i]) for edge in BOX_EDGES for i in edge]
            markers.append(box)

            sphere = Marker(
                header=header,
                ns="object_centers",
                id=track_id,
                type=Marker.SPHERE,
                action=Marker.ADD,
            )
            sphere.pose.position = self.point(det["center"])
            sphere.pose.orientation.w = 1.0
            sphere.scale.x = sphere.scale.y = sphere.scale.z = 0.02
            sphere.color.r, sphere.color.g, sphere.color.b, sphere.color.a = det["rgba"]
            markers.append(sphere)

        return MarkerArray(markers=markers)


def main(args=None):
    rclpy.init(args=args)
    node = MovingObjectTracker()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
