#!/usr/bin/env python3
"""Kamera C920: mendeteksi warna sesuai FASE yang dikirim navigator, lalu mengirim posisi objek di frame bodi.

Fase (dari /nav/phase):
  balls   : bola merah & hijau (3 section obstacle)  -> biru diabaikan (area start tidak terdeteksi)
  transit : tidak ada deteksi (tikungan tajam)
  capture : kotak biru & hijau saja
  finish  : area biru start saja (validasi berhenti)
Keluaran /vision/detections: [cls, x_maju, y_kiri, extra] * N   (cls 0=merah 1=hijau 2=kotak hijau 3=kotak biru 4=area biru)
"""
import math
import os
import time

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import Float32MultiArray, String
from visualization_msgs.msg import Marker, MarkerArray

from pj1_control.geometry import pixel_to_base

NAMES = {0: 'MERAH', 1: 'HIJAU', 2: 'HIJAU', 3: 'BIRU', 4: 'AREA FINISH'}
COLORS = {0: (0, 0, 255), 1: (0, 255, 0), 2: (0, 255, 255), 3: (255, 128, 0), 4: (255, 128, 0)}


def blobs(mask, min_area):
    cs, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    out = []
    for c in cs:
        a = cv2.contourArea(c)
        if a < min_area:
            continue
        x, y, bw, bh = cv2.boundingRect(c)
        if bw < 2 or bh < 2:
            continue
        pts = c.reshape(-1, 2)
        ytop = int(pts[:, 1].min())
        top_x = float(pts[pts[:, 1] <= ytop + 2, 0].mean())
        out.append({'x': x, 'y': y, 'w': bw, 'h': bh, 'area': a, 'cx': x + bw / 2.0, 'cy': y + bh / 2.0,
                    'top_x': top_x, 'top_y': float(ytop)})
    return out


class VisionNode(Node):
    def __init__(self):
        super().__init__('vision_node')
        self.declare_parameter('save_dir', os.path.expanduser('~/pj1_captures'))
        self.declare_parameter('hfov', 1.2217)
        self.declare_parameter('cam_x', 0.09)        # posisi kamera di depan base_link (m)
        self.declare_parameter('cam_h', 0.102)       # tinggi kamera dari lantai (m)
        self.declare_parameter('cam_pitch', 0.26)    # kemiringan ke bawah (rad)
        g = lambda n: self.get_parameter(n).value
        self.save_dir = g('save_dir')
        os.makedirs(self.save_dir, exist_ok=True)
        self.hfov, self.cam_x, self.cam_h, self.pitch = g('hfov'), g('cam_x'), g('cam_h'), g('cam_pitch')

        self.phase = 'balls'
        self.pose = None
        self.captured = {}
        self.snaps = {}
        self.seen = {}
        self.targets = None
        self.targets_t = 0.0
        self.last_shapes = []
        self.flash_text = ''
        self.latest = None
        self.flash_until = 0.0
        self.size = (480, 640)
        self.kernel = np.ones((3, 3), np.uint8)

        self.create_subscription(Image, '/camera/image_raw', self.on_image, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.create_subscription(String, '/nav/phase', self.on_phase, 10)
        self.create_subscription(String, '/capture/request', self.on_request, 10)
        self.create_subscription(Float32MultiArray, '/capture/targets', self.on_targets, 10)
        self.ann_pub = self.create_publisher(Image, '/camera/annotated', 5)
        self.cap_pub = self.create_publisher(Image, '/capture/last', 5)
        self.det_pub = self.create_publisher(Float32MultiArray, '/vision/detections', 10)
        self.status_pub = self.create_publisher(String, '/capture/status', 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/capture_markers', 10)
        self.create_timer(0.5, self.slow_timer)
        self.get_logger().info(f'Vision siap. Capture disimpan di {self.save_dir}')

    def on_odom(self, m):
        self.pose = (m.pose.pose.position.x, m.pose.pose.position.y)

    def on_phase(self, m):
        if m.data != self.phase:
            self.phase = m.data
            self.get_logger().info(f'Fase vision: {self.phase}')

    def on_targets(self, m):
        if len(m.data) >= 4:
            self.targets, self.targets_t = tuple(m.data[:4]), time.time()

    @staticmethod
    def to_msg(bgr, header=None):
        out = Image()
        if header is not None:
            out.header = header
        out.height, out.width = bgr.shape[:2]
        out.encoding = 'bgr8'
        out.step = out.width * 3
        out.data = np.ascontiguousarray(bgr).tobytes()
        return out

    def state(self, name):
        if name in self.captured:
            return 'OK (CAPTURED)'
        if time.time() - self.seen.get(name, -9.0) < 1.0:
            return 'TERDETEKSI'
        return '--'

    def status_text(self):
        return f"BIRU: {self.state('biru')}   HIJAU: {self.state('hijau')}"

    def project(self, u, v, z, W, H):
        r = pixel_to_base(u, v, W, H, self.hfov, self.cam_x, self.cam_h, self.pitch, z)
        if r is None or not (0.0 < r[0] < 3.0):
            return None
        return r

    # ------------------------------------------------------------------ gambar masuk
    def on_image(self, msg):
        if msg.encoding not in ('rgb8', 'bgr8'):
            self.get_logger().warn(f'Encoding tidak didukung: {msg.encoding}', throttle_duration_sec=5.0)
            return
        raw = np.frombuffer(msg.data, dtype=np.uint8).reshape((msg.height, msg.step))
        img = raw[:, :msg.width * 3].reshape((msg.height, msg.width, 3))
        bgr = img[:, :, ::-1].copy() if msg.encoding == 'rgb8' else img.copy()
        self.latest = bgr
        H, W = bgr.shape[:2]
        self.size = (H, W)
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)

        def mk(lo, hi):
            return cv2.morphologyEx(cv2.inRange(hsv, lo, hi), cv2.MORPH_OPEN, self.kernel)

        dets, shapes = [], []

        def keep(b):                                   # buang blob yang terpotong tepi gambar
            return b['x'] > 1 and b['x'] + b['w'] < W - 1 and b['y'] > 1

        if self.phase == 'balls':
            red = mk((0, 120, 50), (10, 255, 255)) | mk((170, 120, 50), (180, 255, 255))
            green = mk((40, 100, 50), (85, 255, 255))
            for cls, m in ((0, red), (1, green)):
                for b in blobs(m, 12):
                    r = self.project(b['cx'], b['cy'], 0.02, W, H) if keep(b) else None
                    if r:
                        dets.append((cls, r[0], r[1], 0.0))
                        shapes.append((cls, b, r))
        elif self.phase == 'capture':
            green = mk((40, 100, 50), (85, 255, 255))
            blue = mk((100, 120, 40), (130, 255, 255))
            tg = self.targets if (self.targets is not None and time.time() - self.targets_t < 0.5) else None
            for cls, m in ((2, green), (3, blue)):
                for b in blobs(m, 40):
                    if b['y'] <= 1 or tg is None:
                        continue
                    r = self.project(b['cx'], b['cy'], 0.002, W, H)
                    tx, ty = (tg[2], tg[3]) if cls == 2 else (tg[0], tg[1])   # hanya kotak target (area start biru ditolak)
                    if r and math.hypot(r[0] - tx, r[1] - ty) < 0.45:
                        cut = b['x'] <= 1 or b['x'] + b['w'] >= W - 1
                        dets.append((cls, r[0], r[1], 1.0 if cut else 0.0))
                        shapes.append((cls, b, r))
                        self.seen['biru' if cls == 3 else 'hijau'] = time.time()
        elif self.phase == 'finish':
            blue = mk((100, 120, 40), (130, 255, 255))
            bl = blobs(blue, 150)
            if bl:
                b = max(bl, key=lambda t: t['area'])
                r = self.project(b['top_x'], b['top_y'], 0.002, W, H)   # tepi jauh area biru
                if r:
                    dets.append((4, r[0], r[1], 0.0))
                    shapes.append((4, b, r))

        dm = Float32MultiArray()
        dm.data = [float(v) for d in dets for v in d]
        self.det_pub.publish(dm)

        ann = bgr.copy()
        for cls, b, r in shapes:
            thick = 3 if cls in (2, 3) else 2
            cv2.rectangle(ann, (b['x'], b['y']), (b['x'] + b['w'], b['y'] + b['h']), COLORS[cls], thick)
            label = f'{NAMES[cls]} TERDETEKSI {r[0]:.2f}m' if cls in (2, 3) else f'{NAMES[cls]} {r[0]:.2f}m'
            cv2.putText(ann, label, (b['x'], max(b['y'] - 6, 12)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, COLORS[cls], 2)
        cv2.line(ann, (W // 2, H - 30), (W // 2, H), (255, 255, 255), 2)
        cv2.rectangle(ann, (0, 0), (W, 26), (0, 0, 0), -1)
        cv2.putText(ann, self.status_text() + f'   [{self.phase}]', (8, 19), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 2)
        if time.time() < self.flash_until:
            cv2.rectangle(ann, (0, H // 2 - 40), (W, H // 2 + 40), (0, 160, 0), -1)
            cv2.putText(ann, self.flash_text, (W // 2 - 190, H // 2 + 14), cv2.FONT_HERSHEY_SIMPLEX, 1.2, (255, 255, 255), 3)
        self.last_shapes = shapes
        self.ann_pub.publish(self.to_msg(ann, msg.header))

    # ------------------------------------------------------------------ capture atas perintah navigator
    def on_request(self, m):
        name = m.data
        if name in self.captured or self.latest is None:
            return
        raw = self.latest.copy()
        snap = raw.copy()
        H, W = snap.shape[:2]
        stamp = time.strftime('%Y%m%d_%H%M%S')
        path = os.path.join(self.save_dir, f'{name}_{stamp}.jpg')
        want = 3 if name == 'biru' else 2
        for cls, b, r in self.last_shapes:               # bounding box kotak biru & hijau yang terdeteksi
            if cls not in (2, 3):
                continue
            thick = 4 if cls == want else 2              # target yang di-capture digambar lebih tebal
            cv2.rectangle(snap, (b['x'], b['y']), (b['x'] + b['w'], b['y'] + b['h']), COLORS[cls], thick)
            label = f"{'BIRU' if cls == 3 else 'HIJAU'} {r[0]:.2f}m"
            cv2.putText(snap, label, (b['x'], max(b['y'] - 8, 80)), cv2.FONT_HERSHEY_SIMPLEX, 0.6, COLORS[cls], 2)
        cv2.rectangle(snap, (0, 0), (W, 60), (0, 140, 0), -1)
        cv2.putText(snap, f'CAPTURED: {name.upper()}', (12, 42), cv2.FONT_HERSHEY_SIMPLEX, 1.2, (255, 255, 255), 3)
        cv2.imwrite(path, snap)                          # file utama: dengan bounding box + label
        cv2.imwrite(os.path.join(self.save_dir, f'{name}_{stamp}_raw.jpg'), raw)   # salinan polos (cadangan)
        self.snaps[name] = snap
        self.captured[name] = self.pose
        self.flash_text = f'CAPTURED {name.upper()}!'
        self.flash_until = time.time() + 2.0
        self.get_logger().info(f'CAPTURED {name.upper()} -> {path}')
        self.slow_timer()

    def composite(self):
        ph, pw = 240, 320
        panels = []
        for name in ('biru', 'hijau'):
            img = self.snaps.get(name)
            if img is None:
                p = np.zeros((ph, pw, 3), np.uint8)
                cv2.putText(p, f'{name.upper()}: belum capture', (12, ph // 2), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (200, 200, 200), 2)
            else:
                p = cv2.resize(img, (pw, ph))
            panels.append(p)
        return np.hstack(panels)

    def slow_timer(self):
        st = String()
        st.data = self.status_text()
        self.status_pub.publish(st)
        self.cap_pub.publish(self.to_msg(self.composite()))
        arr = MarkerArray()
        for i, (name, pos) in enumerate(self.captured.items()):
            if pos is None:
                continue
            sph = Marker()
            sph.header.frame_id = 'odom'
            sph.ns, sph.id, sph.type, sph.action = 'capture', 2 * i, Marker.SPHERE, Marker.ADD
            sph.pose.position = Point(x=pos[0], y=pos[1], z=0.05)
            sph.pose.orientation.w = 1.0
            sph.scale.x = sph.scale.y = sph.scale.z = 0.12
            sph.color.r, sph.color.g, sph.color.b, sph.color.a = (0.0, 0.4, 1.0, 1.0) if name == 'biru' else (0.0, 1.0, 0.2, 1.0)
            txt = Marker()
            txt.header.frame_id = 'odom'
            txt.ns, txt.id, txt.type, txt.action = 'capture', 2 * i + 1, Marker.TEXT_VIEW_FACING, Marker.ADD
            txt.pose.position = Point(x=pos[0], y=pos[1], z=0.3)
            txt.pose.orientation.w = 1.0
            txt.scale.z = 0.12
            txt.color.r = txt.color.g = txt.color.b = txt.color.a = 1.0
            txt.text = f'CAPTURED {name.upper()}'
            arr.markers += [sph, txt]
        if arr.markers:
            self.marker_pub.publish(arr)


def main():
    rclpy.init()
    node = VisionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
