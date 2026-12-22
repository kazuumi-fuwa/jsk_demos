#!/usr/bin/env python3
"""How many head-camera images really arrive, per topic and per way of receiving. READ ONLY, about 45 s.

A viewer may show a picture while our scripts get none: it may read another topic, or ask for lost
messages again ("reliable") where the scripts do not ("best effort"). One combination at a time, so
that they do not take bandwidth from each other.
"""
import argparse
import time

import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage, Image

DEPTH, COLOR = '/head_camera/d435/depth/image_rect_raw', '/head_camera/d435/color/image_raw'
TOPICS = ((COLOR + '/compressed', CompressedImage), (DEPTH + '/compressedDepth', CompressedImage),
          (DEPTH + '/compressed', CompressedImage), (DEPTH, Image))


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--seconds', type=float, default=4., help='per combination')
    args = p.parse_args()
    rclpy.init()
    node = rclpy.create_node('fuwa_count_images')

    def spin(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.05)
    try:
        spin(3.)
        for topic, kind in TOPICS:
            info = node.get_publishers_info_by_topic(topic)
            offered = ', '.join(sorted({i.qos_profile.reliability.name for i in info})) or 'NO PUBLISHER'
            print(f'{topic}  (offered: {offered}; {node.count_subscribers(topic)} subscriber(s))', flush=True)
            for name, policy in (('best effort', ReliabilityPolicy.BEST_EFFORT), ('reliable', ReliabilityPolicy.RELIABLE)):
                got = []
                sub = node.create_subscription(kind, topic, lambda m: got.append(
                    (len(m.data), getattr(m, 'format', '') or m.encoding)), QoSProfile(depth=5, reliability=policy))
                spin(1.)                    # connecting
                got.clear()
                spin(args.seconds)
                node.destroy_subscription(sub)
                size = f', {sum(n for n, _ in got) / len(got) / 1000:.0f} kB, {got[-1][1]}' if got else ''
                print(f'    {name:<12}{len(got) / args.seconds:5.1f} Hz{size}', flush=True)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
