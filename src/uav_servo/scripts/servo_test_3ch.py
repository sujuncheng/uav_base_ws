#!/usr/bin/env python3
"""3路舵机交互式测试脚本（发布 geometry_msgs/Point 至 /arduino_ros）."""

import rospy
from geometry_msgs.msg import Point


def main():
    rospy.init_node("uav_servo_test_3ch")
    topic = rospy.get_param("~topic", "/arduino_ros")
    pub = rospy.Publisher(topic, Point, queue_size=10)

    point = Point(90.0, 90.0, 90.0)
    print("3 路舵机测试 | 输入格式: [通道 0/1/2/a] [角度 0-180]，输入 q 退出")
    print("示例: '0 180' 将舵机0转到180度，'a 90' 将全部舵机复位到90度")

    while not rospy.is_shutdown():
        try:
            raw = input(">> ").strip()
            if not raw:
                continue
            if raw.lower() == "q":
                break

            axis, val_str = raw.split()
            value = max(0.0, min(180.0, float(val_str)))

            if axis == "0":
                point.x = value
            elif axis == "1":
                point.y = value
            elif axis == "2":
                point.z = value
            elif axis.lower() == "a":
                point.x = point.y = point.z = value
            else:
                print("无效通道，请输入 0 / 1 / 2 / a")
                continue

            pub.publish(point)
            rospy.loginfo("Published %s: [%.1f, %.1f, %.1f]", topic, point.x, point.y, point.z)
        except ValueError:
            print("格式错误，请输入: [通道] [角度]")
        except (EOFError, KeyboardInterrupt, rospy.ROSInterruptException):
            break


if __name__ == "__main__":
    main()
