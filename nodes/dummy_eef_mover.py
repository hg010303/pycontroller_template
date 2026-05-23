#!/usr/bin/env python
"""Demo node that wiggles the Panda end-effector via EE-frame delta commands.

Publishes a slow sinusoidal velocity-like Twist on the
``equilibrium_delta_eef`` topic of the modified
``cartesian_impedance_example_controller``. The EE oscillates along its own X
axis and yaws around its own Z axis, demonstrating that the controller
correctly interprets the deltas in the *current* end-effector frame.
"""
from __future__ import annotations

import math

import rospy
from geometry_msgs.msg import Twist


def main() -> None:
    rospy.init_node("dummy_eef_mover")
    delta_topic = rospy.get_param(
        "~delta_topic",
        "/cartesian_impedance_example_controller/equilibrium_delta_eef",
    )
    rate_hz = float(rospy.get_param("~rate", 20.0))
    period_s = float(rospy.get_param("~cycle_period", 6.0))
    amplitude_lin = float(rospy.get_param("~amplitude_lin", 0.04))  # m/s peak
    amplitude_rot = float(rospy.get_param("~amplitude_rot", 0.3))  # rad/s peak
    start_delay_s = float(rospy.get_param("~start_delay", 5.0))

    pub = rospy.Publisher(delta_topic, Twist, queue_size=1)
    rospy.loginfo(
        f"dummy_eef_mover → {delta_topic} at {rate_hz} Hz "
        f"(period={period_s}s, v_peak={amplitude_lin} m/s, w_peak={amplitude_rot} rad/s)"
    )
    rospy.loginfo(f"Waiting {start_delay_s}s for the controller to settle...")
    rospy.sleep(start_delay_s)

    dt = 1.0 / rate_hz
    rate = rospy.Rate(rate_hz)
    t0 = rospy.Time.now().to_sec()
    while not rospy.is_shutdown():
        t = rospy.Time.now().to_sec() - t0
        phase = 2.0 * math.pi * t / period_s
        # Per-tick delta = velocity * dt. Sinusoidal in EE-x, 90° phase-shifted
        # sinusoidal yaw around EE-z, so translation and rotation peak at
        # opposite ends of the cycle.
        msg = Twist()
        msg.linear.x = amplitude_lin * math.cos(phase) * dt
        msg.angular.z = amplitude_rot * math.cos(phase + math.pi / 2.0) * dt
        pub.publish(msg)
        rate.sleep()


if __name__ == "__main__":
    main()
