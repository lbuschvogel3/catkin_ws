#!/usr/bin/python3
import rospy
import numpy as np

from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped, TwistStamped
from scipy.spatial.transform import Rotation as R

# Camera pitch down angle (degrees)
CAM_PITCH_DEG = 30.0

# Rotation from camera frame to vehicle frame
# Camera pitched DOWN around Y axis
R_cam_to_body = R.from_euler(
    'y',
    -np.deg2rad(CAM_PITCH_DEG),
    degrees=False
)

def odom_cb(msg):
    # --- Extract pose ---
    p = msg.pose.pose.position
    q = msg.pose.pose.orientation
    
    # Camera orientation
    q_cam = [q.x, q.y, q.z, q.w]
    R_cam = R.from_quat(q_cam).as_dcm()
    
    # Apply camera->body rotation
    R_body = R_cam_to_body.as_dcm() @ R_cam
    q_body = R.from_dcm(R_body).as_quat()
    
    # --- Publish Pose ---
    pose = PoseStamped()
    pose.header = msg.header
    pose.header.frame_id = "odom"  # Add frame_id
    pose.pose.position.x = p.x
    pose.pose.position.y = p.y
    pose.pose.position.z = p.z
    pose.pose.orientation.x = q_body[0]
    pose.pose.orientation.y = q_body[1]
    pose.pose.orientation.z = q_body[2]
    pose.pose.orientation.w = q_body[3]
    pose_pub.publish(pose)
    
    # --- Publish Twist (ROTATED) ---
    twist = TwistStamped()
    twist.header = msg.header
    twist.header.frame_id = "odom"  # Add frame_id
    
    # Rotate linear velocity from camera to body frame
    v_cam = np.array([
        msg.twist.twist.linear.x,
        msg.twist.twist.linear.y,
        msg.twist.twist.linear.z
    ])
    v_body = R_cam_to_body.as_dcm() @ v_cam
    
    twist.twist.linear.x = v_body[0]
    twist.twist.linear.y = v_body[1]
    twist.twist.linear.z = v_body[2]
    
    # Rotate angular velocity from camera to body frame
    w_cam = np.array([
        msg.twist.twist.angular.x,
        msg.twist.twist.angular.y,
        msg.twist.twist.angular.z
    ])
    w_body = R_cam_to_body.as_dcm() @ w_cam
    
    twist.twist.angular.x = w_body[0]
    twist.twist.angular.y = w_body[1]
    twist.twist.angular.z = w_body[2]
    
    twist_pub.publish(twist)
    
# def odom_cb(msg):
#     # --- Extract pose ---
#     p = msg.pose.pose.position
#     q = msg.pose.pose.orientation

#     # Camera orientation
#     q_cam = [q.x, q.y, q.z, q.w]

#     # Convert to rotation matrix (Jetson-compatible)
#     R_cam = R.from_quat(q_cam).as_dcm()

#     # Apply camera->body rotation
#     R_body = R_cam_to_body.as_dcm() @ R_cam

#     # Convert back to quaternion
#     q_body = R.from_dcm(R_body).as_quat()

#     # --- Publish Pose ---
#     pose = PoseStamped()
#     pose.header = msg.header
#     pose.pose.position.x = p.x
#     pose.pose.position.y = p.y
#     pose.pose.position.z = p.z
#     pose.pose.orientation.x = q_body[0]
#     pose.pose.orientation.y = q_body[1]
#     pose.pose.orientation.z = q_body[2]
#     pose.pose.orientation.w = q_body[3]
#     pose_pub.publish(pose)

#     # --- Publish Twist ---
#     twist = TwistStamped()
#     twist.header = msg.header
#     twist.twist = msg.twist.twist
#     twist_pub.publish(twist)

if __name__ == "__main__":
    rospy.init_node("vio_node")
    rospy.loginfo("Running vio_node with camera pitch compensation...")

    pose_pub = rospy.Publisher(
        "/mavros/vision_pose/pose",
        PoseStamped,
        queue_size=10
    )
    twist_pub = rospy.Publisher(
        "/mavros/vision_pose/twist",
        TwistStamped,
        queue_size=10
    )

    rospy.Subscriber(
        "/camera/odom/sample",
        Odometry,
        odom_cb,
        queue_size=10
    )

    rospy.spin()

