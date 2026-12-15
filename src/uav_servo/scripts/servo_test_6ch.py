#!/usr/bin/env python3
"""6路舵机交互式测试脚本（发布 std_msgs/Int32MultiArray 至 /arduino_ros）."""

import rospy
from std_msgs.msg import Int32MultiArray


def main():
    rospy.init_node("uav_servo_test_6ch")
    topic = rospy.get_param("~topic", "/arduino_ros")
    pub = rospy.Publisher(topic, Int32MultiArray, queue_size=10)

    angles = [90, 90, 90, 90, 90, 90]
    print("6 路舵机测试 | 输入格式: [通道 0-5/a] [角度 0-180]，输入 q 退出")
    print("示例: '0 180' 将舵机0转到180度，'a 90' 将全部舵机复位到90度")

    while not rospy.is_shutdown():
        try:
            raw = input(">> ").strip()
            if not raw:
                continue
            if raw.lower() == "q":
                break

            cmd, val_str = raw.split()
            val = max(0, min(180, int(val_str)))

            if cmd.lower() == "a":
                angles = [val] * 6
            else:
                idx = int(cmd)
                if 0 <= idx <= 5:
                    angles[idx] = val
                else:
                    print("索引超出范围，请输入 0-5 或 a")
                    continue

            msg = Int32MultiArray(data=angles)
            pub.publish(msg)
            rospy.loginfo("Published %s: %s", topic, str(angles))
        except ValueError:
            print("格式错误，请输入: [通道] [角度]")
        except (EOFError, KeyboardInterrupt, rospy.ROSInterruptException):
            break


if __name__ == "__main__":
    main()
