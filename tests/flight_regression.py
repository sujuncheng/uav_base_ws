"""Integration checks with simulated ROS messages. Launch via run_ros_tests.sh only."""
import math
import os
import socket
import subprocess
import sys
from time import monotonic, sleep

import rospy
from geometry_msgs.msg import PoseStamped, TwistStamped
from mavros_msgs.msg import PositionTarget, State
from mavros_msgs.srv import CommandBool, CommandBoolResponse, CommandTOL, CommandTOLResponse, SetMode, SetModeResponse
from rosgraph_msgs.msg import Clock
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, String, Time
from std_srvs.srv import Trigger, TriggerResponse


def wait_for(predicate, seconds=6):
    until = monotonic() + seconds
    while monotonic() < until:
        if predicate():
            return
        sleep(0.025)
    raise AssertionError("Timeout in %s, state=%s" % (case, phase))


def run(*args):
    log = os.path.join(os.environ["ROS_HOME"], case + ".log")
    with open(log, "a") as stream:
        return subprocess.Popen(args, stdout=stream, stderr=subprocess.STDOUT)


def pub(name, msg):
    return rospy.Publisher(name, msg, queue_size=2)


def sub(name, msg, callback):
    return rospy.Subscriber(name, msg, callback, queue_size=5)


def phase_cb(msg):
    global phase
    phase = msg.data


def trigger(name):
    return rospy.ServiceProxy("/uav_ctrl/" + name, Trigger)().success


def land_cb(_):
    requested.append(monotonic())
    if case == "authority":
        sleep(0.6)  # Pilot takes over while the primary RPC is still in flight.
    return CommandTOLResponse(success=False, result=1)


def mode_cb(req):
    modes.append(req.custom_mode)
    return SetModeResponse(mode_sent=False)


def emit(_):
    now = rospy.Time.now()
    if case == "sim_session":
        clock.publish(Clock(clock=now))
    if state_on:
        state = State(connected=True, armed=armed, mode=mode)
        state.header.stamp = now
        state_pub.publish(state)
    if not pose_on:
        return
    pose = PoseStamped()
    pose.header.stamp = now - rospy.Duration(lag)
    pose.header.frame_id = "map"
    pose.pose.orientation.w = 1
    pose.pose.position.x = 0.4
    pose_pub.publish(pose)
    if odom_on:
        odom = Odometry(child_frame_id="body")
        odom.header.stamp = pose.header.stamp
        odom.header.frame_id = "camera_init"
        odom.pose.pose = pose.pose
        odom_pub.publish(odom)
    velocity = TwistStamped()
    velocity.header = pose.header
    speed_pub.publish(velocity)


def reject_landing(_):
    requested.append(monotonic())
    return TriggerResponse(success=False, message="fixture rejected")


def send_feedback(_):
    ready_pub.publish(Bool(data=True))
    ctrl_pub.publish(String(data="POSE_CTRL" if goals else "HOVER"))
    if goals:
        receipt = Time(data=goals[-1].header.stamp)
        accepted_pub.publish(receipt)
        reached_pub.publish(receipt)


if [name for _, name in socket.if_nameindex()] != ["lo"] or os.environ["ROS_MASTER_URI"] != "http://127.0.0.1:11311":
    raise RuntimeError("Requires isolated loopback. Use tests/run_ros_tests.sh")
case = sys.argv[1]
rospy.init_node("regression")
mode = "POSCTL" if case == "authority" else "OFFBOARD"
state_on, odom_on = True, case != "no_odom"
armed, pose_on = True, True
arm_calls = []
phase = ""
lag = 4 if case == "freshness" else 0
goals, points, requested, modes = [], [], [], []
state_pub = pub("/mavros/state", State)
pose_pub = pub("/mavros/local_position/pose", PoseStamped)
odom_pub = pub("/Odometry", Odometry)
speed_pub = pub("/mavros/local_position/velocity_local", TwistStamped)
cmd = pub("/uav_ctrl/cmd_vel", TwistStamped)
subscriptions = [sub("/uav_ctrl/state", String, phase_cb),
                 sub("/mavros/setpoint_raw/local", PositionTarget, points.append),
                 sub("/uav_ctrl/cmd_pose", PoseStamped, goals.append)]
services = [rospy.Service("/mavros/cmd/land", CommandTOL, land_cb),
            rospy.Service("/mavros/set_mode", SetMode, mode_cb)]
if case == "sim_session":
    def arm_cb(req):
        arm_calls.append(req.value)
        return CommandBoolResponse(success=True, result=0)
    services.append(rospy.Service("/mavros/cmd/arming", CommandBool, arm_cb))
    mode, armed = "POSCTL", False
    clock = pub("/clock", Clock)
    rospy.set_param("/use_sim_time", True)

timer = rospy.Timer(rospy.Duration(0.04), emit)
binary = "waypoint_demo.py" if case.endswith("_py") else "waypoint_demo_cpp"

if case == "sim_session":
    ctrl = run("roslaunch", "uav_ctrl", "ctrl.launch", "if_physical:=false", "sim_auto_start:=true")
    wait_for(lambda: phase == "PRE_OFFBOARD")
    pose_on = False
    sleep(1.6)
    assert phase == "WAIT_FCU" and not modes and not arm_calls
    pose_on = True
    wait_for(lambda: modes)
    mode = "OFFBOARD"
    wait_for(lambda: arm_calls)
    armed = True
    wait_for(lambda: phase == "HOVER")
    assert trigger("land")
    wait_for(lambda: requested)
    mode = "AUTO.LAND"
    sleep(0.4)
    armed = False
    mode = "OFFBOARD"
    wait_for(lambda: phase == "LANDED")
    previous = list(modes)
    sleep(2.6)
    assert phase == "LANDED" and arm_calls == [True] and previous == modes
elif case.startswith("watch_") or case == "no_odom":
    flag = "--skip-odom-check" if case == "no_odom" else "--" + case.split("_")[1]
    script = run("bash", "start_physical_demo.sh", flag)
    wait_for(lambda: phase == "POSE_CTRL", 14)
    assert rospy.get_param("/uav_ctrl_node/use_ext_odom") == odom_on
    if case == "no_odom":
        assert trigger("hover")
        assert script.wait(timeout=4) != 0
        assert phase == "PAUSED"
    else:
        odom_on = False
        wait_for(lambda: requested)
        assert script.wait(timeout=5) != 0
        wait_for(lambda: phase == "LAND_FAILED", 10)
        assert len(requested) == 4 and modes == ["AUTO.LAND"] * 4
        assert pose_pub.get_num_connections() > 0
        mode = "POSCTL"
        wait_for(lambda: phase == "RELEASED")
elif case.startswith("reject_"):
    ready_pub = pub("/uav_ctrl/ready", Bool)
    ctrl_pub = pub("/uav_ctrl/state", String)
    accepted_pub = pub("/uav_ctrl/accepted_stamp", Time)
    reached_pub = pub("/uav_ctrl/reached_stamp", Time)
    rejected_pub = pub("/uav_ctrl/rejected_stamp", Time)
    cancelled_pub = pub("/uav_ctrl/cancelled_stamp", Time)
    subscriptions.append(sub("/uav_ctrl/goal_heartbeat", Time, lambda _: None))
    services.append(rospy.Service("/uav_ctrl/land", Trigger, reject_landing))
    feedback = rospy.Timer(rospy.Duration(0.05), send_feedback)
    rospy.set_param("/mission/waypoints", [[0, 0, 1]])
    mission = run("rosrun", "uav_demo", binary, "__name:=mission")
    assert mission.wait(timeout=7) == 1 and len(requested) == 1
else:
    ctrl = run("roslaunch", "uav_ctrl", "ctrl.launch", "if_physical:=true")
    if case == "freshness":
        wait_for(lambda: phase == "WAIT_FCU")
        sleep(1.4)
        assert phase == "WAIT_FCU" and not points
        lag = 0
        wait_for(lambda: phase == "HOVER")
        velocity = TwistStamped()
        velocity.header.frame_id = "base_link"
        velocity.header.stamp = rospy.Time.now() - rospy.Duration(4)
        velocity.twist.linear.x = velocity.twist.linear.y = 0.8
        cmd.publish(velocity)
        sleep(0.25)
        assert phase == "HOVER"
        velocity.header.stamp = rospy.Time.now()
        cmd.publish(velocity)
        wait_for(lambda: phase == "VEL_CTRL" and points[-1].velocity.x > 0)
        v = points[-1].velocity
        assert abs(math.hypot(v.x, v.y) - 0.8) < 1e-6
        wait_for(lambda: phase == "HOVER")
        state_on = False
        wait_for(lambda: phase == "LINK_LOST")
        assert not trigger("land") and not requested
    elif case == "authority":
        wait_for(lambda: phase == "WAIT_OFFBOARD")
        assert not trigger("land") and not requested
        mode = "OFFBOARD"
        wait_for(lambda: phase == "HOVER")
        assert trigger("land")
        wait_for(lambda: requested)
        mode = "POSCTL"
        wait_for(lambda: phase == "RELEASED")
        sleep(1.8)
        assert not modes and len(requested) == 1
    elif case.startswith("hover_"):
        wait_for(lambda: phase == "HOVER")
        rospy.set_param("/mission/waypoints", [[0, 0, 1]])
        mission = run("rosrun", "uav_demo", binary, "__name:=mission")
        wait_for(lambda: phase == "POSE_CTRL" and goals and points[-1].position.x < 0.39)
        assert goals[0].header.frame_id == "map"
        assert not trigger("land")  # another node cannot land an active goal
        count = len(goals)
        assert len({m.header.stamp.to_nsec() for m in goals}) == 1
        assert trigger("hover")
        assert mission.wait(timeout=4) == 1
        sleep(1.25)
        assert phase == "PAUSED" and len(goals) == count and not requested
        assert trigger("resume")
        wait_for(lambda: phase == "HOVER")
        mission = run("rosrun", "uav_demo", binary, "__name:=mission")
        wait_for(lambda: phase == "POSE_CTRL")
        mission.kill()
        mission.wait(timeout=3)
        wait_for(lambda: phase == "HOVER")
        assert not requested
    else:
        raise ValueError(case)
print("PASS", case, phase, "land requests", len(requested))
