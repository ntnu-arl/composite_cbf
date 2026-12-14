#!/usr/bin/env python3
"""Velocity step sequence for identifying ANYmal's velocity tracking (identify_tau.py). ROS 1.

Publishes geometry_msgs/TwistStamped (frame `base`) at 50 Hz on ANYmal's path following input, the same
input the CBF output uses, so the fit covers the CBF's real command path (mux -> locomotion).

THIS MOVES THE ROBOT and nothing filters it: supervised, open space, operator stop ready.
- ANYmal standing, in path following / autonomous mode (the mux passes this input only then).
- composite_cbf must NOT publish on the same topic: start the stack in shadow mode
  (CBF_CMD_OUT=/composite_cbf/safe_cmd_twist_stamped) or stop the ros2_launch_composite_cbf service.
- No planner / art_planner and no ANYmal path following running.
- Ctrl-C (or a stop from ANYmal's operator interface) ends it; on exit it publishes zero.

Every sequence returns close to its start. It prints the space it needs before starting.

Example (in a ROS 1 container on ANYmal's master, e.g. the bridge_params service):
  python3 step_cmd.py --axis x                      # default levels, 2.5 s per level
  python3 step_cmd.py --axis y --levels 0.2,0,-0.2,0 --hold 3
"""
import argparse
import sys

import rosgraph
import rospy
from geometry_msgs.msg import TwistStamped

DEFAULT_LEVELS = {
    # start from standstill, reverse, brake from a higher speed, step down while walking, step through zero
    "x": [0.3, 0.0, -0.3, 0.0, 0.5, 0.0, -0.5, 0.0, 0.4, 0.15, 0.0, -0.4, -0.15, 0.0, 0.3, -0.3, 0.0],
    "y": [0.2, 0.0, -0.2, 0.0, 0.35, 0.0, -0.35, 0.0, 0.3, -0.3, 0.0],
    "yaw": [0.4, 0.0, -0.4, 0.0, 0.8, 0.0, -0.8, 0.0],
}
LIMITS = {"x": 0.8, "y": 0.5, "yaw": 1.0}  # hard caps [m/s, rad/s]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--axis", choices=("x", "y", "yaw"), required=True)
    ap.add_argument("--levels", help="comma-separated command levels, held --hold s each (default per axis)")
    ap.add_argument("--hold", type=float, default=2.5, help="[s] per level (>= 5 x the expected tau)")
    ap.add_argument("--topic", default="/path_planning_and_following/twist")
    ap.add_argument("--frame", default="base")
    ap.add_argument("--rate", type=float, default=50.0)
    ap.add_argument("--countdown", type=float, default=5.0, help="[s] zero commands before the first step")
    a = ap.parse_args(rospy.myargv()[1:])

    levels = [float(x) for x in a.levels.split(",")] if a.levels else DEFAULT_LEVELS[a.axis]
    if levels[-1] != 0.0:
        levels.append(0.0)
    cap = LIMITS[a.axis]
    if max(abs(x) for x in levels) > cap:
        sys.exit(f"levels exceed the {cap} cap for axis {a.axis}")

    pos = [0.0]
    for x in levels:
        pos.append(pos[-1] + x * a.hold)
    unit = "rad" if a.axis == "yaw" else "m"
    print(f"axis {a.axis}, levels {levels}, {a.hold:.1f} s each, {len(levels) * a.hold:.0f} s in total")
    print(f"commanded excursion: {min(pos):+.2f} .. {max(pos):+.2f} {unit}, end {pos[-1]:+.2f} {unit} "
          "(plus overshoot / drift: keep at least 1 m extra free space)")

    # Ctrl-C is handled here (not by rospy), so that the zero command still goes out
    rospy.init_node("step_cmd", anonymous=True, disable_signals=True)
    pub = rospy.Publisher(a.topic, TwistStamped, queue_size=1)
    rate = rospy.Rate(a.rate)

    def send(val):
        m = TwistStamped()
        m.header.stamp = rospy.Time.now()
        m.header.frame_id = a.frame
        if a.axis == "x":
            m.twist.linear.x = val
        elif a.axis == "y":
            m.twist.linear.y = val
        else:
            m.twist.angular.z = val
        pub.publish(m)

    def hold(val, duration):
        t_end = rospy.Time.now() + rospy.Duration(duration)
        while rospy.Time.now() < t_end:
            send(val)
            rate.sleep()

    rospy.sleep(0.5)  # let subscribers connect
    pubs = [n for t, nodes in rosgraph.Master("/step_cmd").getSystemState()[0] if t == a.topic for n in nodes]
    others = [n for n in pubs if n != rospy.get_name()]
    print(f"publishing on {a.topic}: {pub.get_num_connections()} subscriber(s); other publishers: {others or 'none'}")
    print("  (/ros_bridge is always listed: bidirectional bridge entry. It must stay silent: CBF in shadow mode.)")
    try:
        print(f"countdown {a.countdown:.1f} s, Ctrl-C to abort")
        hold(0.0, a.countdown)
        for i, x in enumerate(levels):
            print(f"[{i + 1}/{len(levels)}] {a.axis} = {x:+.2f}")
            hold(x, a.hold)
        print("done")
    except (KeyboardInterrupt, rospy.ROSInterruptException):
        print("\naborted: publishing zero")
    finally:
        try:
            hold(0.0, 0.5)
        finally:
            rospy.signal_shutdown("done")


if __name__ == "__main__":
    main()
