#!/usr/bin/env python3
"""One strict YAML loader for the shell and both ROS launch entry points."""
import os
import sys

import rosgraph.names as names
import rospy
import yaml
from uav_client import validate_mission


class UniqueLoader(yaml.SafeLoader):
    def construct_mapping(self, node, deep=False):
        self.flatten_mapping(node)
        seen = set()
        for key, _ in node.value:
            field = self.construct_object(key)
            if not isinstance(field, str) or field in seen:
                raise ValueError("Invalid or duplicate field %r" % field)
            seen.add(field)
        return super().construct_mapping(node, deep)


def load(path):
    with open(path, encoding="utf8") as stream:
        params = yaml.load(stream, Loader=UniqueLoader)
    if not isinstance(params, dict):
        raise ValueError("Expected a waypoint configuration")
    validate_mission(**params)
    return params


def main():
    args = rospy.myargv()[1:]
    programs = {"--cpp": "waypoint_demo_cpp", "--py": "waypoint_demo.py"}
    if len(args) not in (1, 2) or args[0] not in programs:
        raise ValueError("Expected --cpp or --py and a mission file")
    mappings = names.load_mappings(sys.argv)
    name = mappings.get("__name", "waypoint_demo")
    if not names.is_legal_base_name(name):
        raise ValueError("Invalid mission node name")
    ns = names.ns_join(names.get_ros_namespace(), name)
    path = args[1] if len(args) == 2 else rospy.get_param(ns + "/config_file")
    # No node or command publisher exists before the entire file has been validated.
    rospy.set_param(ns, load(path))
    mappings["__name"] = name
    remaps = [key + ":=" + value for key, value in mappings.items()]
    os.execvp("rosrun", ["rosrun", "uav_demo", programs[args[0]], *remaps])


if __name__ == "__main__":
    try:
        main()
    except (OSError, KeyError, TypeError, ValueError, OverflowError, yaml.YAMLError, rospy.ROSException) as exc:
        sys.exit("[ERROR] 任务配置加载失败 " + str(exc))
