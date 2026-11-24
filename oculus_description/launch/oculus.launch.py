from launch import LaunchDescription
from launch.substitutions import Command, FindExecutable, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():

    robot_description_content = Command([
        PathJoinSubstitution([
            FindExecutable(name="xacro")
        ]),
        " ",
        PathJoinSubstitution([
            FindPackageShare("oculus_description"),
            "urdf",
            "test_oculus.urdf.xacro",
        ]),
    ])

    robot_description = {
        "robot_description": robot_description_content
    }

    controller_manager_config = PathJoinSubstitution([
        FindPackageShare("oculus_description"),
        "config",
        "test_controller.yaml",
    ])

    # Remapped to /oculus/robot_description to avoid clashing with another robot_description
    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="oculus_robot_state_publisher",
        parameters=[robot_description],
        remappings=[
            ("/robot_description", "/oculus/robot_description"),
        ],
        output="screen",
    )

    controller_manager_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        name="oculus_controller_manager",
        parameters=[
            controller_manager_config,
            {"use_sim_time": False},
        ],
        remappings=[
            ("/robot_description", "/oculus/robot_description"),
        ],
        output="screen",
    )

    oculus_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["oculus_broadcaster", "--controller-manager", "/oculus_controller_manager"],
        output="screen",
    )

    return LaunchDescription([
        robot_state_publisher,
        controller_manager_node,
        oculus_broadcaster_spawner,
    ])