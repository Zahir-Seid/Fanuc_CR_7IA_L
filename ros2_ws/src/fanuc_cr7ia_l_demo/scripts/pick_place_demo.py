#!/usr/bin/env python3
"""Run the scripted PCB pick-and-place once.

See the fanuc_cr7ia_l_demo README for launch instructions. The motion logic
lives in fanuc_cr7ia_l_demo.pick_place so the sorting manager can reuse it.
"""

import argparse
import sys

import rclpy

from fanuc_cr7ia_l_demo.pick_place import BINS, PickPlace


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        '--bin', default='accept', choices=sorted(BINS),
        help='destination bin (default: accept)')
    args = parser.parse_args(argv)

    rclpy.init()
    node = PickPlace()
    try:
        node.run(args.bin)
    except Exception as exc:  # noqa: BLE001 - report and exit non-zero
        node.get_logger().error(str(exc))
        return 1
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
