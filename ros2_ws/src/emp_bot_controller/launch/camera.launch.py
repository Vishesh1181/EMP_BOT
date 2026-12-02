from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    rgbd_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=[
            "/rgbd_camera/image@sensor_msgs/msg/Image@gz.msgs.Image",
            "/rgbd_camera/depth_image@sensor_msgs/msg/Image@gz.msgs.Image",
            "/rgbd_camera/camera_info@sensor_msgs/msg/CameraInfo@gz.msgs.CameraInfo",
        ],
        parameters=[{"override_frame_id": "rgbd_camera_optical_frame"}],
        output="screen",
    )
    detector = Node(
        package="emp_bot_controller",
        executable="color_detector",
        parameters=[{"use_sim_time": True}],
        output="screen",
    )
    return LaunchDescription([rgbd_bridge, detector])
