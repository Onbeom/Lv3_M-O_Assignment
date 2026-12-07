#!/usr/bin/env python3
"""PC viewer for the Pi relay /camera/color/jpeg (sensor_msgs/CompressedImage). Subscribe only.
Shows the image with a pixel grid; click two corners to print an ROI x,y,w,h (in the ORIGINAL 640x480 camera pixels).

    source tools/lyrical_env.bash; export ROS_DOMAIN_ID=23; python3 lessons/13-react/view_jpeg.py
"""
import cv2
from datetime import datetime
import time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage

SRC_W, SRC_H = 640, 480


class Viewer(Node):
    def __init__(self):
        super().__init__('p3_jpeg_viewer')
        self.img = None; self.clicks = []; self.last_frame = None
        self.create_subscription(CompressedImage, '/camera/color/jpeg', self.on, qos_profile_sensor_data)

    def on(self, m):
        a = cv2.imdecode(np.frombuffer(bytes(m.data), np.uint8), cv2.IMREAD_COLOR)
        if a is not None:
            self.img = a
            self.last_frame = time.monotonic()


def main():
    rclpy.init(); n = Viewer()
    win = 'wrist D435 (click 2 corners for ROI, q to quit)'
    cv2.namedWindow(win)

    def click(ev, x, y, *_):
        if ev == cv2.EVENT_LBUTTONDOWN and n.img is not None:
            n.clicks = (n.clicks + [(int(x), int(y))])[-2:]   # window shows the image resized to 640x480 = camera pixels
            if len(n.clicks) == 2:
                (x0, y0), (x1, y1) = n.clicks
                roi = (min(x0, x1), min(y0, y1), abs(x1 - x0), abs(y1 - y0))
                if not roi[2] or not roi[3]:
                    print('폭과 높이가 있는 네모가 되도록 두 모서리를 다시 클릭하세요.', flush=True)
                    return
                value = ','.join(map(str, roi))
                name = datetime.now().strftime('p3_capture_measure_%Y%m%d_%H%M%S_%f')
                print('ROI --roi ' + value, flush=True)
                print('Pi 측정 명령 (숫자 치환 없이 그대로 실행):\n'
                      'python3 -B ./make_capture_profile.py measure '
                      '--out ~/' + name + ' --roi ' + value, flush=True)
    cv2.setMouseCallback(win, click)
    print('카메라 JPEG 수신 대기: /camera/color/jpeg (영상이 없으면 Pi 카메라 launch와 relay를 확인하세요.)', flush=True)
    next_notice = time.monotonic() + 5.
    while rclpy.ok():
        rclpy.spin_once(n, timeout_sec=.05)
        if n.img is not None:
            v = cv2.resize(n.img, (SRC_W, SRC_H))
            for x in range(0, SRC_W, 80):
                cv2.line(v, (x, 0), (x, SRC_H), (80, 80, 80), 1)
            for y in range(0, SRC_H, 80):
                cv2.line(v, (0, y), (SRC_W, y), (80, 80, 80), 1)
            if len(n.clicks) == 2:
                cv2.rectangle(v, n.clicks[0], n.clicks[1], (0, 255, 0), 2)
            if time.monotonic() - n.last_frame > 3.:
                cv2.putText(v, 'STALE: no new camera frame', (20, 30), cv2.FONT_HERSHEY_SIMPLEX, .7, (0, 0, 255), 2)
        else:
            v = np.zeros((SRC_H, SRC_W, 3), np.uint8)
            cv2.putText(v, 'Waiting for /camera/color/jpeg', (20, 50), cv2.FONT_HERSHEY_SIMPLEX, .7, (255, 255, 255), 2)
            cv2.putText(v, 'Check Pi camera launch and JPEG relay', (20, 90), cv2.FONT_HERSHEY_SIMPLEX, .6, (180, 180, 180), 1)
            if time.monotonic() >= next_notice:
                print('아직 JPEG 수신 없음: Pi 카메라/relay와 PC-Pi ROS 연결을 확인하세요.', flush=True)
                next_notice = time.monotonic() + 5.
        cv2.imshow(win, v)
        if cv2.waitKey(20) & 0xFF == ord('q'):
            break
    cv2.destroyAllWindows(); n.destroy_node(); rclpy.shutdown()


if __name__ == '__main__':
    main()
