import json
import os
import time
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String
from cv_bridge import CvBridge
from ament_index_python.packages import get_package_share_directory


def extract_face_descriptor(bgr_face: np.ndarray) -> np.ndarray:
    """Compute a fast, lighting-robust local face feature vector (CLAHE + Grid HOG + YCrCb/HSV Hist)."""
    face = cv2.resize(bgr_face, (128, 128), interpolation=cv2.INTER_AREA)
    gray = cv2.cvtColor(face, cv2.COLOR_BGR2GRAY)
    clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(4, 4))
    eq = clahe.apply(gray)

    # 1. Downsampled normalized intensity patch (16x16 = 256 dims)
    patch = cv2.resize(eq, (16, 16), interpolation=cv2.INTER_AREA).astype(np.float32).flatten()
    patch -= patch.mean()
    patch /= (np.linalg.norm(patch) + 1e-6)

    # 2. 4x4 grid gradient orientation histograms (4*4*8 = 128 dims)
    gx = cv2.Sobel(eq, cv2.CV_32F, 1, 0, ksize=3)
    gy = cv2.Sobel(eq, cv2.CV_32F, 0, 1, ksize=3)
    mag, ang = cv2.cartToPolar(gx, gy, angleInDegrees=True)
    hog_feats = []
    cell = 32
    for r in range(4):
        for c in range(4):
            cm = mag[r * cell:(r + 1) * cell, c * cell:(c + 1) * cell]
            ca = ang[r * cell:(r + 1) * cell, c * cell:(c + 1) * cell] % 180.0
            hist, _ = np.histogram(ca, bins=8, range=(0.0, 180.0), weights=cm)
            hist = hist.astype(np.float32)
            hist /= (np.linalg.norm(hist) + 1e-6)
            hog_feats.append(hist)
    hog_vec = np.concatenate(hog_feats)
    hog_vec /= (np.linalg.norm(hog_vec) + 1e-6)

    # 3. Color distribution in YCrCb (Cr, Cb) & HSV (H, S) — captures skin/hair/beard cues
    ycrcb = cv2.cvtColor(face, cv2.COLOR_BGR2YCrCb)
    h_cr = cv2.calcHist([ycrcb], [1], None, [16], [0, 256]).flatten()
    h_cb = cv2.calcHist([ycrcb], [2], None, [16], [0, 256]).flatten()
    hsv = cv2.cvtColor(face, cv2.COLOR_BGR2HSV)
    h_h = cv2.calcHist([hsv], [0], None, [16], [0, 180]).flatten()
    h_s = cv2.calcHist([hsv], [1], None, [16], [0, 256]).flatten()
    col_vec = np.concatenate([h_cr, h_cb, h_h, h_s]).astype(np.float32)
    col_vec /= (np.linalg.norm(col_vec) + 1e-6)

    # Weighted concatenation
    desc = np.concatenate([0.35 * patch, 0.45 * hog_vec, 0.20 * col_vec])
    desc /= (np.linalg.norm(desc) + 1e-6)
    return desc


class FaceGreeterNode(Node):
    """Real-time face detection, local gallery comparison, and familiar-person greeting."""
    def __init__(self):
        super().__init__('face_greeter')
        self.declare_parameter('match_threshold', 0.72)
        self.declare_parameter('snapshot_dir', '/home/jetson/ros2_slam_ws/snapshots')

        self.threshold = float(self.get_parameter('match_threshold').value)
        self.snapshot_dir = str(self.get_parameter('snapshot_dir').value)
        os.makedirs(self.snapshot_dir, exist_ok=True)

        self.bridge = CvBridge()
        self.img_sub = self.create_subscription(Image, '/front_camera/image_raw', self.image_cb, 5)
        self.ann_pub = self.create_publisher(Image, '/face_recognition/annotated_image', 5)
        self.greet_pub = self.create_publisher(String, '/greeting_event', 10)

        # Load OpenCV Haar frontal face cascade
        cascade_candidates = [
            '/usr/share/opencv4/haarcascades/haarcascade_frontalface_default.xml',
            '/usr/share/opencv4/haarcascades/haarcascade_frontalface_alt2.xml',
        ]
        self.detector = None
        for path in cascade_candidates:
            if os.path.exists(path):
                det = cv2.CascadeClassifier(path)
                if not det.empty():
                    self.detector = det
                    self.get_logger().info(f'Loaded face cascade: {path}')
                    break
        if self.detector is None:
            raise RuntimeError('No OpenCV Haar face cascade found!')

        # Load known faces gallery
        self.gallery = []
        self._load_gallery()

        self.last_greet_time = {}
        self.saved_familiar = False
        self.saved_stranger = False
        self.active_banner = ''
        self.banner_until = 0.0
        self.frame_count = 0

    def _detect_faces(self, bgr):
        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
        gray = cv2.equalizeHist(gray)
        faces = self.detector.detectMultiScale(
            gray, scaleFactor=1.12, minNeighbors=4, minSize=(36, 36)
        )
        return faces if len(faces) > 0 else []

    def _load_gallery(self):
        pkg_dir = get_package_share_directory('courtyard_patrol_bot')
        faces_dir = os.path.join(pkg_dir, 'known_faces')
        name_map = {
            'laowang': ('LaoWang', '老王', 'Hello LaoWang! Welcome Home!'),
        }
        if not os.path.isdir(faces_dir):
            self.get_logger().warn(f'No known_faces dir at {faces_dir}')
            return

        for fname in sorted(os.listdir(faces_dir)):
            if not fname.lower().endswith(('.png', '.jpg', '.jpeg')):
                continue
            key = os.path.splitext(fname)[0].lower()
            fpath = os.path.join(faces_dir, fname)
            img = cv2.imread(fpath)
            if img is None:
                continue
            faces = self._detect_faces(img)
            if len(faces) > 0:
                x, y, w, h = max(faces, key=lambda b: b[2] * b[3])
                roi = img[y:y + h, x:x + w]
            else:
                # Center crop fallback
                H, W = img.shape[:2]
                roi = img[int(H * 0.12):int(H * 0.88), int(W * 0.12):int(W * 0.88)]
            desc = extract_face_descriptor(roi)
            en_name, zh_name, greeting = name_map.get(key, (key, key, f'Hello {key}!'))
            self.gallery.append({
                'key': key,
                'en_name': en_name,
                'zh_name': zh_name,
                'greeting': greeting,
                'desc': desc,
            })
            self.get_logger().info(f'Registered known face: {en_name} ({zh_name}) from {fname}')

    def image_cb(self, msg: Image):
        self.frame_count += 1
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().warn(f'cv_bridge error: {e}')
            return

        ann = frame.copy()
        now = time.time()

        # Draw HUD header bar on camera image
        cv2.rectangle(ann, (0, 0), (ann.shape[1], 32), (20, 26, 36), -1)
        cv2.putText(
            ann,
            f'YARD_BOT FRONT CAM | FACE COMPARE (Gallery: {len(self.gallery)}) | Thresh: {self.threshold:.2f}',
            (10, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.52, (140, 200, 255), 1, cv2.LINE_AA
        )

        faces = self._detect_faces(frame)
        for (x, y, w, h) in faces:
            roi = frame[y:y + h, x:x + w]
            desc = extract_face_descriptor(roi)

            best_score = -1.0
            best_person = None
            for person in self.gallery:
                score = float(np.dot(desc, person['desc']))
                if score > best_score:
                    best_score = score
                    best_person = person

            if best_person is not None and best_score >= self.threshold:
                color = (45, 220, 90)
                label = f"{best_person['en_name']} [FAMILIAR] {best_score*100:.1f}%"
                cv2.rectangle(ann, (x, y), (x + w, y + h), color, 3)
                cv2.rectangle(ann, (x, max(34, y - 26)), (x + max(w, 260), y), color, -1)
                cv2.putText(ann, label, (x + 5, max(52, y - 7)), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (10, 20, 10), 2, cv2.LINE_AA)

                self.active_banner = f"GREETING: {best_person['greeting']}"
                self.banner_until = now + 5.0

                last_t = self.last_greet_time.get(best_person['key'], 0.0)
                if now - last_t > 12.0:
                    self.last_greet_time[best_person['key']] = now
                    evt = {
                        'type': 'familiar_greeting',
                        'name': best_person['zh_name'],
                        'en_name': best_person['en_name'],
                        'similarity': round(best_score, 4),
                        'greeting': f"你好，{best_person['zh_name']}！欢迎回家！",
                        'timestamp': round(now, 2),
                    }
                    out_msg = String()
                    out_msg.data = json.dumps(evt, ensure_ascii=False)
                    self.greet_pub.publish(out_msg)
                    self.get_logger().info(
                        f"[GREETER] 识别到熟人【{best_person['zh_name']}】(相似度 {best_score:.3f} >= {self.threshold:.2f}) -> 主动打招呼: 你好，{best_person['zh_name']}！欢迎回家！"
                    )

                if not self.saved_familiar:
                    self.saved_familiar = True
                    # Draw banner before saving snapshot
                    snap = ann.copy()
                    cv2.rectangle(snap, (0, snap.shape[0] - 48), (snap.shape[1], snap.shape[0]), (25, 130, 55), -1)
                    cv2.putText(snap, self.active_banner, (16, snap.shape[0] - 16), cv2.FONT_HERSHEY_SIMPLEX, 0.72, (255, 255, 255), 2, cv2.LINE_AA)
                    cv2.imwrite(os.path.join(self.snapshot_dir, 'greeted_laowang.png'), snap)
            else:
                color = (30, 145, 255)
                label = f"STRANGER (sim: {max(0.0, best_score)*100:.1f}%)"
                cv2.rectangle(ann, (x, y), (x + w, y + h), color, 3)
                cv2.rectangle(ann, (x, max(34, y - 26)), (x + max(w, 230), y), color, -1)
                cv2.putText(ann, label, (x + 5, max(52, y - 7)), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (15, 15, 15), 2, cv2.LINE_AA)

                last_t = self.last_greet_time.get('_stranger', 0.0)
                if now - last_t > 12.0:
                    self.last_greet_time['_stranger'] = now
                    evt = {
                        'type': 'stranger_detected',
                        'similarity': round(max(0.0, best_score), 4),
                        'note': '检测到陌生访客，不触发熟人问候，继续巡逻',
                        'timestamp': round(now, 2),
                    }
                    out_msg = String()
                    out_msg.data = json.dumps(evt, ensure_ascii=False)
                    self.greet_pub.publish(out_msg)
                    self.get_logger().info(
                        f"[GREETER] 检测到陌生访客 (最高相似度 {best_score:.3f} < {self.threshold:.2f}) -> 仅记录警戒，不打招呼"
                    )

                if not self.saved_stranger:
                    self.saved_stranger = True
                    snap = ann.copy()
                    cv2.rectangle(snap, (0, snap.shape[0] - 42), (snap.shape[1], snap.shape[0]), (30, 95, 180), -1)
                    cv2.putText(snap, 'STATUS: Unknown Visitor Detected (No Greeting)', (16, snap.shape[0] - 14), cv2.FONT_HERSHEY_SIMPLEX, 0.62, (255, 255, 255), 2, cv2.LINE_AA)
                    cv2.imwrite(os.path.join(self.snapshot_dir, 'detected_stranger.png'), snap)

        if now < self.banner_until and self.active_banner:
            cv2.rectangle(ann, (0, ann.shape[0] - 46), (ann.shape[1], ann.shape[0]), (25, 130, 55), -1)
            cv2.putText(ann, self.active_banner, (16, ann.shape[0] - 15), cv2.FONT_HERSHEY_SIMPLEX, 0.72, (255, 255, 255), 2, cv2.LINE_AA)

        out_img = self.bridge.cv2_to_imgmsg(ann, encoding='bgr8')
        out_img.header = msg.header
        self.ann_pub.publish(out_img)


def main(args=None):
    rclpy.init(args=args)
    node = FaceGreeterNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
