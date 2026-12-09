#!/usr/bin/env python3
"""Privileged teleport proxy: serves ros_gz_interfaces/srv/SetEntityPose where lego_node expects
Gazebo's (default /world/default/set_pose) and records every call as an app CLAIM.

In mock mode nothing else serves that service, so lego_node's brick teleports would otherwise be
silently dropped (Lego::set_model_state returns when the service is absent). Each call is republished
on /roboloop/claims/entity_pose as geometry_msgs/PoseStamped with header.frame_id = entity name and
header.stamp = receive time. The poses are the app's belief; the evaluator scores them against its own
shadow world and never treats them as truth. Always answers success=True (like Gazebo would).
"""
import argparse

import rclpy
from geometry_msgs.msg import PoseStamped
from ros_gz_interfaces.srv import SetEntityPose


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--service", default="/world/default/set_pose")
    ap.add_argument("--topic", default="/roboloop/claims/entity_pose")
    args = ap.parse_args()
    rclpy.init()
    node = rclpy.create_node("roboloop_set_pose_proxy")
    pub = node.create_publisher(PoseStamped, args.topic, 1000)

    def handle(req, resp):
        msg = PoseStamped()
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.header.frame_id = req.entity.name
        msg.pose = req.pose
        pub.publish(msg)
        resp.success = True
        return resp

    node.create_service(SetEntityPose, args.service, handle)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()


if __name__ == "__main__":
    main()
