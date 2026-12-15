"""Lightweight pure-Python/NumPy TF tree supporting full 3D transform chaining.

Avoids importing tf2_ros to keep memory footprint minimal while accurately
projecting 3D sensor frames (including inverted LiDAR mounts) into the 2D map plane.
"""
from collections import deque
import math
from typing import Dict, Optional, Tuple

import numpy as np


def _normalize_frame(frame_id: str) -> str:
    return frame_id.lstrip("/").strip()


def quat_to_matrix(qx: float, qy: float, qz: float, qw: float) -> np.ndarray:
    """Convert quaternion (x, y, z, w) to a 3x3 rotation matrix."""
    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if norm < 1e-12:
        return np.eye(3, dtype=np.float64)
    x, y, z, w = qx / norm, qy / norm, qz / norm, qw / norm
    xx, yy, zz = x * x, y * y, z * z
    xy, xz, yz = x * y, x * z, y * z
    wx, wy, wz = w * x, w * y, w * z
    return np.array([
        [1.0 - 2.0 * (yy + zz), 2.0 * (xy - wz), 2.0 * (xz + wy)],
        [2.0 * (xy + wz), 1.0 - 2.0 * (xx + zz), 2.0 * (yz - wx)],
        [2.0 * (xz - wy), 2.0 * (yz + wx), 1.0 - 2.0 * (xx + yy)],
    ], dtype=np.float64)


def make_transform(tx: float, ty: float, tz: float,
                   qx: float, qy: float, qz: float, qw: float) -> np.ndarray:
    """Build a 4x4 homogeneous transform matrix from translation + quaternion."""
    mat = np.eye(4, dtype=np.float64)
    mat[:3, :3] = quat_to_matrix(qx, qy, qz, qw)
    mat[0, 3] = tx
    mat[1, 3] = ty
    mat[2, 3] = tz
    return mat


def invert_transform(mat: np.ndarray) -> np.ndarray:
    """Invert a rigid 4x4 homogeneous transform matrix."""
    inv = np.eye(4, dtype=np.float64)
    rot_t = mat[:3, :3].T
    inv[:3, :3] = rot_t
    inv[:3, 3] = -(rot_t @ mat[:3, 3])
    return inv


def yaw_from_matrix(mat: np.ndarray) -> float:
    """Extract planar yaw (radians, CCW around +Z) from a 4x4 transform."""
    return math.atan2(float(mat[1, 0]), float(mat[0, 0]))


def yaw_from_quaternion(qx: float, qy: float, qz: float, qw: float) -> float:
    """Extract yaw angle (radians) from a quaternion."""
    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    return math.atan2(siny_cosp, cosy_cosp)


def quaternion_from_yaw(yaw: float) -> Tuple[float, float, float, float]:
    """Build a planar (x, y, z, w) quaternion from yaw in radians."""
    half = 0.5 * yaw
    return (0.0, 0.0, math.sin(half), math.cos(half))


class LightTFTree:
    """Latest-value TF graph supporting bidirectional lookup between any two frames."""

    def __init__(self) -> None:
        # edges[parent][child] = 4x4 transform T_parent_child (points in child -> parent)
        self._edges: Dict[str, Dict[str, np.ndarray]] = {}

    def set_transform(
        self,
        parent: str,
        child: str,
        tx: float,
        ty: float,
        tz: float,
        qx: float,
        qy: float,
        qz: float,
        qw: float,
    ) -> None:
        p = _normalize_frame(parent)
        c = _normalize_frame(child)
        if not p or not c or p == c:
            return
        mat = make_transform(tx, ty, tz, qx, qy, qz, qw)
        self._edges.setdefault(p, {})[c] = mat
        self._edges.setdefault(c, {})[p] = invert_transform(mat)

    def clear(self) -> None:
        self._edges.clear()

    def lookup(self, target_frame: str, source_frame: str) -> Optional[np.ndarray]:
        """Return 4x4 matrix T_target_source transforming points from source into target."""
        target = _normalize_frame(target_frame)
        source = _normalize_frame(source_frame)
        if not target or not source:
            return None
        if target == source:
            return np.eye(4, dtype=np.float64)
        if target not in self._edges or source not in self._edges:
            return None

        # BFS from target to source multiplying T_curr_next
        queue = deque([(target, np.eye(4, dtype=np.float64))])
        visited = {target}
        while queue:
            frame, mat = queue.popleft()
            neighbors = self._edges.get(frame)
            if not neighbors:
                continue
            for nxt, edge_mat in neighbors.items():
                if nxt in visited:
                    continue
                chained = mat @ edge_mat
                if nxt == source:
                    return chained
                visited.add(nxt)
                queue.append((nxt, chained))
        return None

    def lookup_2d(self, target_frame: str, source_frame: str) -> Optional[Tuple[float, float, float]]:
        """Return (x, y, yaw) of source_frame expressed in target_frame."""
        mat = self.lookup(target_frame, source_frame)
        if mat is None:
            return None
        return (float(mat[0, 3]), float(mat[1, 3]), yaw_from_matrix(mat))
