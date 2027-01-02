"""Integration checks with simulated ROS messages. Launch via run_ros_tests.sh only."""
import math
import os
from pathlib import Path
import socket
import subprocess
import sys
from time import monotonic, sleep

import rospy
from geometry_msgs.msg import PoseStamped, TwistStamped
from mavros_msgs.msg import ExtendedState, PositionTarget, State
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
    if case == "slow_worker":
        sleep(12)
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
        state = State(connected=connected, armed=armed, mode=mode)
        state.header.stamp = now
        state_pub.publish(state)
    if not pose_on:
        return
    pose = PoseStamped()
    pose.header.stamp = now - rospy.Duration(lag)
    pose.header.frame_id = "map"
    pose.pose.orientation.w = 1
    pose.pose.position.x = 0.4
    if terminal_case:
        pose.pose.position.z = altitude
        ext = ExtendedState(landed_state=landed)
        ext.header.stamp = now
        ext_pub.publish(ext)
        if stream:
            goal = PoseStamped()
            goal.header.stamp, goal.header.frame_id = now, "map"
            goal.pose.position.x = .4
            if stream == "ref":
                ref_pub.publish(goal)
            else:
                goal.pose.position.z = -.22
                if stream == "moved":
                    goal.pose.position.x += .02
                touchdown_pub.publish(goal)
    pose_pub.publish(pose)
    if odom_on and not platform_case:
        odom = Odometry(child_frame_id="body")
        odom.header.stamp = pose.header.stamp
        odom.header.frame_id = "camera_init"
        odom.pose.pose = pose.pose
        if case == "bridge_variance" and inject:
            odom.pose.covariance = [4.] + [0.] * 35
        if bad_cov:
            odom.pose.covariance = [float("nan")] + [0.] * 35
        odom_pub.publish(odom)
        if not real_bridge:
            forwarded = Odometry(child_frame_id="base_link")
            forwarded.header.stamp = odom.header.stamp
            if case == "bridge_unpaired" and inject:
                forwarded.header.stamp -= rospy.Duration(0.215)
            forwarded.header.frame_id = "odom"
            forwarded.pose = odom.pose
            forwarded_pub.publish(forwarded)
    velocity = TwistStamped()
    velocity.header = pose.header
    speed_pub.publish(velocity)


def reject_landing(_):
    requested.append(monotonic())
    if case.startswith("slow_"):
        sleep(4)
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
terminal_case = case.startswith("touchdown_")
rospy.init_node("regression")
platform_case = case in ("platform", "platform_idle")
mode = "POSCTL" if case in ("authority", "platform_idle") else "OFFBOARD"
state_on, odom_on = True, case != "no_odom"
connected, armed, pose_on = True, case != "platform_idle", True
inject = True
real_bridge = platform_case or case in ("bridge_variance", "bridge_reject", "bridge_exit")
bad_cov = False
health, readiness, outputs = [], [], []
arm_calls = []
phase = ""
lag = 4 if case == "freshness" else 0
goals, points, requested, modes = [], [], [], []
# A new subscriber to the platform's MAVROS status can receive a cached value.
state_pub = rospy.Publisher("/mavros/state", State, queue_size=2, latch=platform_case)
pose_pub = pub("/mavros/local_position/pose", PoseStamped)
odom_pub = pub("/Odometry", Odometry)
if not real_bridge:
    forwarded_pub = pub("/mavros/odometry/out", Odometry)
speed_pub = pub("/mavros/local_position/velocity_local", TwistStamped)
cmd = pub("/uav_ctrl/cmd_vel", TwistStamped)
subscriptions = [sub("/uav_ctrl/state", String, phase_cb),
                 sub("/uav_ctrl/localization_status", String, lambda m: health.append(m.data)),
                 sub("/uav_ctrl/ready", Bool, lambda m: readiness.append(m.data)),
                 sub("/mavros/odometry/out", Odometry, outputs.append),
                 sub("/mavros/setpoint_raw/local", PositionTarget, points.append),
                 sub("/uav_ctrl/cmd_pose", PoseStamped, goals.append)]
services = [rospy.Service("/mavros/cmd/land", CommandTOL, land_cb),
            rospy.Service("/mavros/set_mode", SetMode, mode_cb)]
if terminal_case:
    altitude, landed, stream = 0., ExtendedState.LANDED_STATE_IN_AIR, None
    ref_pub = pub("/uav_ctrl/cmd_pose_ref", PoseStamped)
    touchdown_pub = pub("/uav_ctrl/cmd_touchdown", PoseStamped)
    ext_pub = pub("/mavros/extended_state", ExtendedState)

    def lock_cb(req):
        arm_calls.append(req.value)
        return CommandBoolResponse(success=case != "touchdown_reject", result=0)

    services.append(rospy.Service("/mavros/cmd/arming", CommandBool, lock_cb))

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
elif case.startswith(("reject_", "stale_", "slow_cpp", "slow_py")):
    ready_pub = pub("/uav_ctrl/ready", Bool)
    ctrl_pub = pub("/uav_ctrl/state", String)
    accepted_pub = pub("/uav_ctrl/accepted_stamp", Time)
    reached_pub = pub("/uav_ctrl/reached_stamp", Time)
    rejected_pub = pub("/uav_ctrl/rejected_stamp", Time)
    cancelled_pub = pub("/uav_ctrl/cancelled_stamp", Time)
    subscriptions.append(sub("/uav_ctrl/goal_heartbeat", Time, lambda _: None))
    services.append(rospy.Service("/uav_ctrl/land", Trigger, reject_landing))
    feedback = rospy.Timer(rospy.Duration(0.05), send_feedback)
    if case.startswith("slow_"):
        rospy.set_param("/mission", {"waypoints": [[0, 0, 1]], "landing_timeout": 0.4})
        mission = run("rosrun", "uav_demo", binary, "__name:=mission")
        wait_for(lambda: requested)
        assert mission.wait(timeout=2) == 1 and len(requested) == 1
    elif case.startswith("reject_"):
        rospy.set_param("/mission/waypoints", [[0, 0, 1]])
        mission = run("rosrun", "uav_demo", binary, "__name:=mission")
        assert mission.wait(timeout=7) == 1 and len(requested) == 1
        goals.clear()
        path = Path(os.environ["ROS_HOME"]) / "valid.yaml"
        path.write_text("frame_id: takeoff\nwaypoints: [[0.25, 0, 1]]\nstartup_timeout: 3\n")
        launch = "waypoint_" + case.split("_")[1] + ".launch"
        launched = run("roslaunch", "uav_demo", launch, "config_file:=" + str(path))
        launched.wait(timeout=8)
        assert goals and goals[-1].header.frame_id == "takeoff" and len(requested) == 2
    else:
        launch = "waypoint_" + case.split("_")[1] + ".launch"
        path = Path(os.environ["ROS_HOME"]) / "incomplete.yaml"
        for config in ("frame_id: map", "waypoints: []", "wayponts: [[0,0,1]]",
                       "frameid: takeoff\nwaypoints: [[0,0,1]]",
                       "waypoints: [[0,0,1]]\nwaypoints: [[1,0,1]]",
                       "waypoints: [[0,0,1]]\nlanding_timout: 1"):
            path.write_text(config + "\nstartup_timeout: 1.0\n")
            rospy.set_param("/waypoint_demo/waypoints", [[0.7, 0, 1]])
            shell = run("bash", "-c", 'source devel/setup.bash; SCRIPT_DIR=$PWD; '
                        'source scripts/demo_common.sh; run_waypoints "$1" "$2"', "test", launch, str(path))
            assert shell.wait(timeout=5) != 0 and not goals
            mission = run("roslaunch", "uav_demo", launch, "config_file:=" + str(path))
            mission.wait(timeout=6)
            assert not goals and not rospy.get_param("/waypoint_demo/waypoints", [])
elif platform_case:
    from platform_fixture import run_platform

    def set_fcu_state(*, stream=True, link=True, is_armed=False):
        global state_on, connected, armed
        state_on, connected, armed = stream, link, is_armed

    run_platform(run, wait_for, lambda: phase, goals, outputs, requested, case, set_fcu_state)
elif case in ("bridge_variance", "bridge_unpaired"):
    if real_bridge:
        reports = []
        subscriptions.append(sub("/localization/quality", String, lambda m: reports.append(m.data)))
        bridge = run("roslaunch", "--wait", "px4_realsense_bridge", "bridge_lidar.launch")
    ctrl = run("roslaunch", "uav_ctrl", "ctrl.launch", "if_physical:=true")
    fault = "HIGH_VARIANCE" if real_bridge else "BRIDGE_UNPAIRED"
    check = ("python3", "scripts/check_inputs.py", "physical", "src/uav_ctrl/config/uav_ctrl.yaml")
    wait_for(lambda: health[-1:] == [fault])
    assert run(*check).wait(timeout=11) == 1 and not any(readiness) and not points
    if real_bridge:
        assert reports[-1] == fault
    inject = False
    wait_for(lambda: phase == "HOVER" and readiness[-1] and health[-1] == "OK")
    assert run(*check).wait(timeout=11) == 0
    inject = True
    wait_for(lambda: not readiness[-1] and health[-1] == fault and requested)
elif real_bridge:
    bridge = run("roslaunch", "--wait", "px4_realsense_bridge", "bridge_lidar.launch")
    ctrl = run("roslaunch", "uav_ctrl", "ctrl.launch", "if_physical:=true")
    wait_for(lambda: phase == "HOVER" and health[-1:] == ["OK"] and readiness[-1:] == [True])
    check = ("python3", "scripts/check_inputs.py", "physical", "src/uav_ctrl/config/uav_ctrl.yaml")
    assert run(*check).wait(timeout=11) == 0 and outputs
    if case == "bridge_reject":
        bad_cov = True  # The bridge stays up and receives current samples.
    else:
        bridge.terminate()
        bridge.wait(timeout=8)
    wait_for(lambda: health[-1:] == ["BRIDGE_STALE"] and requested)
    count = len(outputs)
    assert readiness[-1:] == [False] and phase == "LANDING"
    assert run(*check).wait(timeout=11) == 1
    assert count == len(outputs) and not readiness[-1] and health[-1] == "BRIDGE_STALE"
    if bad_cov:
        bad_cov = False
        wait_for(lambda: health[-1] == "OK" and len(outputs) > count)
        assert not readiness[-1]  # Recovery cannot reinstate the old control session.
else:
    ctrl = run("roslaunch", "uav_ctrl", "ctrl.launch", "if_physical:=true")
    if terminal_case:
        wait_for(lambda: phase == "HOVER" and touchdown_pub.get_num_connections())
        stream = "touchdown"  # No previous POSE_REF owner.
        sleep(.18)
        assert phase == "HOVER" and not arm_calls
        stream = "ref"
        wait_for(lambda: phase == "POSE_REF")
        stream = "touchdown"
        wait_for(lambda: phase == "TOUCHDOWN" and points[-1].velocity.z < -.1)
        assert not trigger("land")  # No overlapping normal AUTO.LAND request.
        assert points[-1].type_mask & PositionTarget.IGNORE_PZ
        assert points[-1].type_mask & PositionTarget.IGNORE_YAW
        assert points[-1].yaw_rate == 0. and points[-1].position.x == .4
        landed = ExtendedState.LANDED_STATE_ON_GROUND
        sleep(.55)  # Spurious ground while still 22 cm above the landing site.
        assert not arm_calls and phase == "TOUCHDOWN"
        landed = ExtendedState.LANDED_STATE_IN_AIR
        sleep(.12)
        altitude = -.22
        wait_for(lambda: points[-1].velocity.z < -.275)
        assert not arm_calls  # Stationary at expected map Z without a detector report.
        if case == "touchdown_early_lock":
            armed = False  # Disarmed in flight is not an authorized landing.
            wait_for(lambda: phase == "DISARMED")
            landed = ExtendedState.LANDED_STATE_ON_GROUND
            sleep(.25)
            assert not arm_calls and phase == "DISARMED"
        elif case == "touchdown_native":
            # FCU auto-disarms immediately after its first landed report.
            landed = ExtendedState.LANDED_STATE_ON_GROUND
            sleep(.065)
            armed = False
            wait_for(lambda: phase == "LANDED")
            assert not arm_calls
        elif case == "touchdown_loss":
            stream = "moved"  # A different XY must not renew the original descent.
            wait_for(lambda: phase == "PAUSED")
            stream = "touchdown"
            landed = ExtendedState.LANDED_STATE_ON_GROUND
            sleep(.45)
            assert not arm_calls and phase == "PAUSED" and points[-1].velocity.z == 0.
        elif case == "touchdown_takeover":
            mode = "POSCTL"
            wait_for(lambda: phase == "RELEASED")
            mode, landed = "OFFBOARD", ExtendedState.LANDED_STATE_ON_GROUND
            sleep(.4)
            assert not arm_calls and phase == "RELEASED"
        else:
            landed = ExtendedState.LANDED_STATE_ON_GROUND
            wait_for(lambda: arm_calls)
            sleep(.55)  # Neither an ACK nor a rejection is evidence that the FCU disarmed.
            assert arm_calls == [False] and phase == "TOUCHDOWN" and not readiness[-1]
            if case == "touchdown_reject":
                mode = "POSCTL"
                wait_for(lambda: phase == "RELEASED")
            else:
                armed = False
                wait_for(lambda: phase == "LANDED")
            assert arm_calls == [False]
        assert not requested and not modes
    elif case == "freshness":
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
    elif case == "slow_worker":
        wait_for(lambda: phase == "HOVER")
        assert trigger("land")
        wait_for(lambda: requested)
        before = len(points)
        wait_for(lambda: phase == "LAND_FAILED", 12)
        assert len(points) > before + 50 and len(requested) == 1
        sleep(2.5)
        assert not modes and len(requested) == 1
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
timer.shutdown()
timer.join(1)
if case.startswith(("reject_", "stale_", "slow_cpp", "slow_py")):
    feedback.shutdown()
    feedback.join(1)
print("PASS", case, phase, "land requests", len(requested))
