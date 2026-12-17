"""Configuration for rviz_minimize, pre-matched to yumi_phat_bang Nav2 defaults."""
from dataclasses import dataclass, field
from typing import Dict


@dataclass
class RvizConfig:
    """Topics, frames, and rendering defaults for RvizMinimizeWidget."""

    map_frame: str = "map"
    base_frame: str = "base_link"

    map_topic: str = "/map"
    global_costmap_topic: str = "/global_costmap/costmap"
    global_costmap_updates_topic: str = "/global_costmap/costmap_updates"
    local_costmap_topic: str = "/local_costmap/costmap"
    local_costmap_updates_topic: str = "/local_costmap/costmap_updates"
    plan_topic: str = "/plan"
    global_footprint_topic: str = "/global_costmap/published_footprint"
    local_footprint_topic: str = "/local_costmap/published_footprint"
    pose_topic: str = "/amcl_pose"
    initialpose_topic: str = "/initialpose"
    navigate_action: str = "/navigate_to_pose"

    merged_scan_topic: str = "/merged"
    front_scan_topic: str = "/front_lidar/scan"
    rear_scan_topic: str = "/rear_lidar/scan"

    # Covariance defaults matching nav2_view.rviz
    initialpose_cov_x: float = 0.25
    initialpose_cov_y: float = 0.25
    initialpose_cov_yaw: float = 0.06853891909122467

    # Default robot icon dimensions (meters) used when footprint topic is absent
    robot_length: float = 0.56
    robot_width: float = 0.44

    # Rendering & performance
    max_fps: int = 25
    grid_spacing_m: float = 1.0
    default_layers: Dict[str, bool] = field(default_factory=lambda: {
        "grid": True,
        "map": True,
        "global_costmap": True,
        "local_costmap": True,
        "plan": True,
        "footprint": True,
        "robot": True,
        "merged_scan": True,
        "front_scan": False,
        "rear_scan": False,
    })

    @classmethod
    def from_robot_config(cls, settings: dict) -> "RvizConfig":
        """Build an RvizConfig from yumi_phat_bang's robot_config.json dictionary."""
        return cls(
            map_frame=settings.get("map_frame", "map"),
            base_frame=settings.get("base_frame", "base_link"),
            map_topic=settings.get("map_topic", "/map"),
            pose_topic=settings.get("pose_topic", "/amcl_pose"),
            navigate_action=settings.get("navigate_action", "/navigate_to_pose"),
            front_scan_topic=settings.get("front_scan_topic", "/front_lidar/scan"),
            rear_scan_topic=settings.get("rear_scan_topic", "/rear_lidar/scan"),
        )
