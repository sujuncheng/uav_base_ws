"""Interactive command/acknowledgement check for the template's serial firmware."""
import secrets
import threading

import rospy
from std_msgs.msg import Int32, Int32MultiArray


def main(channels):
    rospy.init_node("uav_servo_test_%dch" % channels)
    pub = rospy.Publisher("/uav_servo/command", Int32MultiArray, queue_size=1)
    confirmed = threading.Event()
    pending_id = None

    def ack(msg):
        if msg.data == pending_id:
            confirmed.set()

    sub = rospy.Subscriber("/uav_servo/ack", Int32, ack, queue_size=1)
    print("每次输入全部 %d 个通道的角度 (0–180)，空格分隔，q 退出。" % channels)
    while not rospy.is_shutdown():
        try:
            raw = input(">> ").strip()
            if raw.lower() == "q":
                break
            angles = list(map(int, raw.split()))
            if len(angles) != channels or any(a < 0 or a > 180 for a in angles):
                raise ValueError
        except ValueError:
            print("通道数或角度不合法")
            continue
        except (KeyboardInterrupt, EOFError):
            break

        if not pub.get_num_connections() or not sub.get_num_connections():
            rospy.logwarn("串口桥或回执未连接，本次未发送")
            continue
        pending_id = secrets.randbelow(2147483647) + 1
        confirmed.clear()
        pub.publish(Int32MultiArray(data=[pending_id] + angles))
        if confirmed.wait(1.0):
            rospy.loginfo("设备已写入命令 %d，未检测机械到位", pending_id)
        else:
            rospy.logwarn("命令 %d 未获确认，执行结果未知，不自动重发", pending_id)
        pending_id = None
