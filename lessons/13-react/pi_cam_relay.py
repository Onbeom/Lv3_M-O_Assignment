#!/usr/bin/env python3
"""D435 컬러 영상을 JPEG로 압축해 PC로 보내는 중계 — Raspberry Pi에서 실행.

원본 /camera/color/image_raw(640×480, 30 Hz ≈ 27 MB/s)는 Wi-Fi에서 조각이 유실돼 PC에 거의 도착하지 못함.
→ Pi 안에서 받아 JPEG(기본 320×240, 품질 80)로 줄여 /camera/color/jpeg (sensor_msgs/CompressedImage, 기본 5 Hz)로 발행.
시연 기록은 Pi 안에서 640×480 원본으로 저장되므로 영향 없음. PC의 VLA 입력만 작아짐(SmolVLM이 어차피 512로 다시 맞춤).

실행: python3 ~/pi_cam_relay.py   (옵션: --ros-args -p width:=320 -p hz:=5.0 -p quality:=80)
기본 320×240(장당 약 10 KB). 그래도 안 오면 width:=240 등으로 더 줄임.
"""
import io
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Image, CompressedImage
from PIL import Image as PILImage


class CamRelay(Node):
    def __init__(self):
        super().__init__('pi_cam_relay')
        self.declare_parameter('hz', 5.0)
        self.declare_parameter('quality', 80)
        self.declare_parameter('width', 320)     # 보낼 가로 픽셀(세로는 비율 유지). 640이면 원본 크기
        self.latest = None
        self.create_subscription(Image, '/camera/color/image_raw', self.on_img, qos_profile_sensor_data)
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST)
        self.pub = self.create_publisher(CompressedImage, '/camera/color/jpeg', qos)
        self.create_timer(1.0 / self.get_parameter('hz').value, self.tick)
        self.sent, self.t0, self.bytes = 0, time.monotonic(), 0
        self.get_logger().info('camera relay: /camera/color/image_raw → /camera/color/jpeg')

    def on_img(self, m):
        self.latest = m

    def tick(self):
        m, self.latest = self.latest, None
        if m is None:
            return
        rgb = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step)[:, :m.width * 3].reshape(m.height, m.width, 3)
        if m.encoding == 'bgr8':
            rgb = rgb[..., ::-1]
        im = PILImage.fromarray(rgb)
        w = int(self.get_parameter('width').value)
        if 0 < w < im.width:
            im = im.resize((w, round(im.height * w / im.width)), PILImage.BILINEAR)
        buf = io.BytesIO()
        im.save(buf, format='JPEG', quality=int(self.get_parameter('quality').value))
        out = CompressedImage(header=m.header, format='jpeg', data=buf.getvalue())
        self.pub.publish(out)
        self.sent += 1
        self.bytes += len(out.data)
        if time.monotonic() - self.t0 > 10:
            dt = time.monotonic() - self.t0
            self.get_logger().info(f'{self.sent / dt:.1f} Hz, 평균 {self.bytes / max(self.sent, 1) / 1024:.0f} KB/장')
            self.sent, self.bytes, self.t0 = 0, 0, time.monotonic()


def main():
    from rclpy.signals import SignalHandlerOptions
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    n = CamRelay()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
