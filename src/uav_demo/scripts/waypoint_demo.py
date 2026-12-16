#!/usr/bin/env python3
"""Load the demo route and delegate the ROS protocol to uav_client."""
import sys

import rospy
from uav_client import run_waypoints_and_land


if __name__ == "__main__":
    rospy.init_node("waypoint_demo_py")
    try:
        success = run_waypoints_and_land(
            rospy.get_param("~waypoints", []),
            frame_id=rospy.get_param("~frame_id", "map"),
            startup_timeout=rospy.get_param("~startup_timeout", 90.0),
            waypoint_timeout=rospy.get_param("~waypoint_timeout", 45.0),
            landing_timeout=rospy.get_param("~landing_timeout", 60.0))
        sys.exit(0 if success else 1)
    except (ValueError, rospy.ServiceException, rospy.ROSException) as exc:
        rospy.logerr("[mission] %s", exc)
        sys.exit(1)
