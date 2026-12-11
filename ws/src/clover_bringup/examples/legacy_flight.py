#!/usr/bin/env python3
"""Use the rospy-compatible flight helpers to take off and land."""

import rospy
from clover.flight import land_wait, navigate_wait


def main() -> None:
    rospy.init_node("example_legacy_flight")
    try:
        navigate_wait(z=1, frame_id="body", auto_arm=True, timeout_sec=15)
        land_wait(timeout_sec=30)
    except (KeyboardInterrupt, rospy.ROSInterruptException):
        pass


if __name__ == "__main__":
    main()
