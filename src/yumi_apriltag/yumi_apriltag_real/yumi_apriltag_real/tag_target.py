"""Tu cac tag nhin thay tinh ra MOT khung dich docking: TF dock_tag.

/detections (goc tag, pixel) + camera_info + measured.yaml (tag nao nam dau) -> TF dock_tag

Goc khung dock_tag la diem xe lui vao, z huong tu tuong ra, x sang phai, y len tren khi nhin vao
tuong. Hai tag cung thay thi giai chung 8 goc: day do rong hon nen goc xoay chinh xac hon mot tag.
Chi con thay mot tag thi van tinh duoc dich, vi biet tag do nam cach dich bao nhieu.
"""
import cv2
import numpy as np
import rclpy
from apriltag_msgs.msg import AprilTagDetectionArray
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo
from tf2_ros import TransformBroadcaster

# Goc tag tren giay theo chieu cua anh (x sang phai, y XUONG): tren trai, tren phai, duoi phai, duoi trai.
SQUARE = np.array([(-1, -1), (1, -1), (1, 1), (-1, 1)]) / 2
# OpenCV can truc giay cung chieu truc anh. dock_tag thi y len, z tu tuong ra: lat nua vong quanh x.
FACE_OUT = np.diag([1.0, -1.0, -1.0, 1.0])


def upright(corners):
    """Bon goc theo thu tu cua SQUARE, tinh theo chieu dung cua ANH.

    Nho vay to giay in hay dan nguoc dau van dung. None neu tag nghieng gan 45 do.
    """
    p = np.asarray(corners, float)
    along, across = p.sum(axis=1), p[:, 0] - p[:, 1]        # u + v va u - v
    order = [along.argmin(), across.argmax(), along.argmax(), across.argmin()]
    return p[order] if len(set(order)) == 4 else None


def solve(found, places, edge, k):
    """(ma tran 4x4 cua dock_tag trong camera, sai so pixel). None neu khong giai duoc.

    found: {ID: 4 goc tag tren anh da nan}, places: {ID: x cua tam tag trong dock_tag}, k: 3x3.
    """
    world, pixels = [], []
    for tag_id, corners in found.items():
        corners = upright(corners)
        if tag_id in places and corners is not None:
            flat = SQUARE * edge + (places[tag_id], 0.0)
            world.append(np.column_stack((flat, np.zeros(4))))
            pixels.append(corners)
    if not world:
        return None
    world, pixels = np.concatenate(world), np.concatenate(pixels)
    # Mot hinh phang nho co the co hai loi giai; IPPE tra ve ca hai, loi giai khop anh hon dung truoc.
    count, turns, moves, errors = cv2.solvePnPGeneric(world, pixels, k, None, flags=cv2.SOLVEPNP_IPPE)
    if not count:
        return None
    turn, move = cv2.solvePnPRefineLM(world, pixels, k, None, turns[0], moves[0])
    out = np.eye(4)
    out[:3, :3], out[:3, 3] = cv2.Rodrigues(turn)[0], move.ravel()
    gap = cv2.projectPoints(world, turn, move, k, None)[0].reshape(-1, 2) - pixels
    return out @ FACE_OUT, float(np.sqrt((gap ** 2).sum(axis=1).mean()))


def spacing(found, a, b, edge):
    """Khoang cach tam tag a toi tam tag b (m), do tren anh bang canh cua tag a."""
    corners = {i: upright(found[i]) for i in (a, b)}
    if any(c is None for c in corners.values()):
        return None
    to_paper = cv2.getPerspectiveTransform(*(np.float32(p) for p in (corners[a], SQUARE * edge)))
    other = cv2.perspectiveTransform(np.float32(corners[b])[None], to_paper)[0]
    return float(np.linalg.norm(other.mean(axis=0)))


def quaternion(m):
    """(x, y, z, w) tu ma tran xoay."""
    turn = cv2.Rodrigues(m[:3, :3])[0].ravel()
    angle = np.linalg.norm(turn)
    axis = turn / angle if angle > 1e-9 else np.zeros(3)
    return (*(axis * np.sin(angle / 2)), np.cos(angle / 2))


class TagTarget(Node):
    def __init__(self):
        super().__init__('tag_target')
        ids = self.declare_parameter('ids', [0]).value
        self.places = dict(zip(ids, self.declare_parameter('places', [0.0]).value))
        self.edge = self.declare_parameter('black_edge', 0.1).value
        self.frame = self.declare_parameter('frame', 'dock_tag').value
        self.k = None
        self.tf = TransformBroadcaster(self)
        self.create_subscription(CameraInfo, 'camera_info', self.on_info, qos_profile_sensor_data)
        self.create_subscription(AprilTagDetectionArray, '/detections', self.on_detections,
                                 qos_profile_sensor_data)

    def on_info(self, msg):
        self.k = np.array(msg.p).reshape(3, 4)[:, :3]           # P: ma tran cua anh DA nan

    def on_detections(self, msg):
        found = {d.id: [(p.x, p.y) for p in d.corners] for d in msg.detections if d.id in self.places}
        result = solve(found, self.places, self.edge, self.k) if self.k is not None else None
        if result is None:
            return
        m, error = result
        if len(found) > 1:
            self.check_paper(found, error)
        out = TransformStamped(header=msg.header, child_frame_id=self.frame)
        t, r = out.transform.translation, out.transform.rotation
        t.x, t.y, t.z = (float(v) for v in m[:3, 3])
        r.x, r.y, r.z, r.w = (float(v) for v in quaternion(m))
        self.tf.sendTransform(out)

    def check_paper(self, found, error):
        """Hai tag khong khop voi khoang cach da khai: noi ro so do duoc de sua measured.yaml."""
        a, b = sorted(found, key=self.places.get)[::len(found) - 1]
        real, told = spacing(found, a, b, self.edge), abs(self.places[a] - self.places[b])
        if error > 0.5 and real is not None and abs(real - told) > 0.002:
            self.get_logger().warn(
                f'tag {a} và {b}: tâm cách nhau đo được {real * 1000:.1f} mm, measured.yaml đang '
                f'khai {told * 1000:.1f} mm. Đo lại bằng thước rồi sửa mục tag.places',
                throttle_duration_sec=10.0)


def main():
    rclpy.init()
    node = TagTarget()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
