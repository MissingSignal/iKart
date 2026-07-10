import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler
from launch.event_handlers import OnProcessStart
from launch.substitutions import Command, LaunchConfiguration

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    can_interface = LaunchConfiguration('can_interface')
    declare_can_interface = DeclareLaunchArgument(
        'can_interface',
        default_value='can0',
        description='Nome interfaccia SocketCAN (es. can0 o slcan0)'
    )

    # Ottieni la directory del pacchetto
    pkg_share = get_package_share_directory('ikart_hardware_interface')

    # File URDF e Controller config
    xacro_file = os.path.join(pkg_share, 'urdf', 'ikart.urdf.xacro')
    controllers_file = os.path.join(pkg_share, 'config', 'ikart_controllers.yaml')

    # Descrizione robot elaborata tramite xacro
    robot_description_content = Command([
        'xacro', ' ', xacro_file,
        ' ', 'can_interface:=', can_interface,
    ])
    robot_description = {
        'robot_description': ParameterValue(robot_description_content, value_type=str)
    }

    # Nodo Robot State Publisher
    robot_state_pub_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='both',
        parameters=[robot_description]
    )

    # Nodo principale di ROS 2 control (Controller Manager)
    control_node = Node(
        package='controller_manager',
        executable='ros2_control_node',
        parameters=[robot_description, controllers_file],
        remappings=[
            ('/ikart_base_controller/odom', '/odom'),
            ('/ikart_base_controller/cmd_vel_unstamped', '/cmd_vel'),
        ],
        output='both',
    )

    # Joint State Broadcaster
    joint_state_broadcaster_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'joint_state_broadcaster',
            '--controller-manager', '/controller_manager',
            '--param-file', controllers_file,
        ],
    )

    # Diff Drive Controller per iKart
    ikart_base_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'ikart_base_controller',
            '--controller-manager', '/controller_manager',
            '--param-file', controllers_file,
        ],
    )

    # Avvia i controller una volta caricato il node manager
    delay_base_controller_after_joint_state_broadcaster_spawner = RegisterEventHandler(
        event_handler=OnProcessStart(
            target_action=joint_state_broadcaster_spawner,
            on_start=[ikart_base_controller_spawner],
        )
    )

    nodes = [
        declare_can_interface,
        robot_state_pub_node,
        control_node,
        joint_state_broadcaster_spawner,
        delay_base_controller_after_joint_state_broadcaster_spawner,
    ]

    return LaunchDescription(nodes)
