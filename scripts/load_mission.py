#!/usr/bin/env python3
"""Validate this file before replacing exactly one private ROS namespace."""
import sys

import rospy
import yaml
from uav_client import validate_mission


def load(path):
    with open(path, encoding="utf8") as stream:
        params = yaml.safe_load(stream)
    if not isinstance(params, dict):
        raise ValueError("Expected a waypoint configuration")
    validate_mission(**params)
    # set_param(dict) replaces the entire subtree in one master call.
    rospy.set_param("/waypoint_demo", params)


if __name__ == "__main__":
    try:
        load(sys.argv[1])
    except (OSError, TypeError, ValueError, yaml.YAMLError, rospy.ROSException) as error:
        sys.exit("[ERROR] 任务配置加载失败 " + str(error))
