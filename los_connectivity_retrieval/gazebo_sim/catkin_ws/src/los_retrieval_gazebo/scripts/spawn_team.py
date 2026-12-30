#!/usr/bin/env python3
"""Spawn the 1-Leader + N_f-Follower differential-drive team in Gazebo 11."""

from __future__ import annotations

import math
import subprocess
import sys
from pathlib import Path
from typing import Tuple

import numpy as np
import rospy
import tf2_ros
from gazebo_msgs.srv import SpawnModel
from geometry_msgs.msg import Pose, TransformStamped

GAZEBO_SIM_DIR = Path(__file__).resolve().parents[4]
PKG_ROOT = GAZEBO_SIM_DIR.parent
FROM_SCRATCH_SRC = PKG_ROOT / "from_scratch" / "src"
for p in (str(GAZEBO_SIM_DIR), str(FROM_SCRATCH_SRC)):
    if p not in sys.path:
        sys.path.insert(0, p)

from connectivity_retrieval_sim import leader_global_plan  # noqa: E402
from los_scene_sim import polyline_sample  # noqa: E402
from public_room_scenes import build_benchmark_scene_and_config  # noqa: E402


def yaw_to_quat(yaw: float) -> Tuple[float, float, float, float]:
    half = 0.5 * yaw
    return (0.0, 0.0, math.sin(half), math.cos(half))


def make_static_tf(
    stamp: rospy.Time,
    parent: str,
    child: str,
    xyz: Tuple[float, float, float] = (0.0, 0.0, 0.0),
) -> TransformStamped:
    msg = TransformStamped()
    msg.header.stamp = stamp
    msg.header.frame_id = parent
    msg.child_frame_id = child
    msg.transform.translation.x = float(xyz[0])
    msg.transform.translation.y = float(xyz[1])
    msg.transform.translation.z = float(xyz[2])
    msg.transform.rotation.w = 1.0
    return msg


def main() -> None:
    rospy.init_node("spawn_los_team", anonymous=False)
    scene_name = rospy.get_param("~scene", "office")
    controller_mode = rospy.get_param("~controller_mode", "refined")
    num_robots_param = int(rospy.get_param("~num_robots", 0))
    xacro_path = rospy.get_param(
        "~xacro_path",
        str(Path(__file__).resolve().parents[1] / "urdf" / "los_diff_robot.urdf.xacro"),
    )

    scene, _, cfg, _ = build_benchmark_scene_and_config(
        scene_name,
        control_dt=0.05,
        controller_mode=controller_mode,
        fast_world=False,
        num_robots=num_robots_param,
    )
    lidar_max_range = max(3.20, float(cfg.sensing_range + cfg.obstacle_probe + 1.50))

    leader_route = leader_global_plan(scene, cfg)
    path_cov = polyline_sample(leader_route, spacing=0.025)
    leader_init_yaw = math.atan2(
        float(path_cov[1, 1] - path_cov[0, 1]),
        float(path_cov[1, 0] - path_cov[0, 0]),
    )

    wheel_radius = 0.0325
    wheel_separation = 0.1317
    lookahead = float(cfg.lookahead)

    rospy.loginfo("Waiting for /gazebo/spawn_urdf_model service...")
    rospy.wait_for_service("/gazebo/spawn_urdf_model", timeout=60.0)
    spawn_srv = rospy.ServiceProxy("/gazebo/spawn_urdf_model", SpawnModel)

    static_broadcaster = tf2_ros.StaticTransformBroadcaster()
    static_transforms = []

    n_robots = scene.starts.shape[0]
    for idx in range(n_robots):
        ns = f"robot_{idx}"
        is_leader = "true" if idx == 0 else "false"
        cmd = [
            "xacro",
            xacro_path,
            f"robot_ns:={ns}",
            f"is_leader:={is_leader}",
            f"body_radius:={cfg.body_radius}",
            f"wheel_radius:={wheel_radius}",
            f"wheel_separation:={wheel_separation}",
            f"lookahead:={lookahead}",
            f"lidar_max_range:={lidar_max_range:.2f}",
            f"lidar_noise_std:={cfg.measurement_std}",
            "odom_source:=world",
        ]
        urdf_xml = subprocess.check_output(cmd, text=True)
        rospy.set_param(f"/{ns}/robot_description", urdf_xml)

        sx = float(scene.starts[idx, 0])
        sy = float(scene.starts[idx, 1])
        if idx == 0:
            spawn_yaw = leader_init_yaw
        else:
            # Face each room follower naturally toward the nearest patrol route point / doorway
            dists = np.hypot(path_cov[:, 0] - sx, path_cov[:, 1] - sy)
            near_pt = path_cov[int(np.argmin(dists))]
            dx, dy = float(near_pt[0] - sx), float(near_pt[1] - sy)
            spawn_yaw = math.atan2(dy, dx) if math.hypot(dx, dy) > 0.05 else leader_init_yaw

        pose = Pose()
        pose.position.x = sx
        pose.position.y = sy
        pose.position.z = 0.002
        qx, qy, qz, qw = yaw_to_quat(spawn_yaw)
        pose.orientation.x = qx
        pose.orientation.y = qy
        pose.orientation.z = qz
        pose.orientation.w = qw

        resp = spawn_srv(
            model_name=ns,
            model_xml=urdf_xml,
            robot_namespace=f"/{ns}",
            initial_pose=pose,
            reference_frame="world",
        )
        if not resp.success:
            rospy.logerr("Failed to spawn %s: %s", ns, resp.status_message)
            sys.exit(1)
        rospy.loginfo(
            "Spawned %s (%s) at (%.2f, %.2f, yaw=%.2f) in scene '%s'",
            ns,
            "LEADER" if idx == 0 else "FOLLOWER",
            pose.position.x,
            pose.position.y,
            spawn_yaw,
            scene_name,
        )

        now = rospy.Time.now()
        static_transforms.extend([
            make_static_tf(now, "map", f"{ns}/odom", (0.0, 0.0, 0.0)),
            make_static_tf(now, f"{ns}/base_link", f"{ns}/hardware_link", (0.0, 0.0, 0.0)),
            make_static_tf(now, f"{ns}/base_link", f"{ns}/lidar_mesh_link", (0.0, 0.0, 0.0)),
            make_static_tf(now, f"{ns}/base_link", f"{ns}/laser_link", (0.0, 0.0, 0.180)),
            make_static_tf(now, f"{ns}/base_link", f"{ns}/left_wheel_link", (0.0, 0.5 * wheel_separation, wheel_radius)),
            make_static_tf(now, f"{ns}/base_link", f"{ns}/right_wheel_link", (0.0, -0.5 * wheel_separation, wheel_radius)),
            make_static_tf(now, f"{ns}/base_link", f"{ns}/front_caster_link", (0.075, 0.0, 0.0144)),
            make_static_tf(now, f"{ns}/base_link", f"{ns}/rear_caster_link", (-0.040, 0.0, 0.0144)),
        ])

    static_broadcaster.sendTransform(static_transforms)
    rospy.set_param("/los_retrieval/team_spawned", True)
    rospy.loginfo("All %d robots spawned in Gazebo (%s). Holding static TF broadcaster...", n_robots, scene_name)
    rospy.spin()


if __name__ == "__main__":
    main()
