from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler
from launch.conditions import IfCondition
from launch.events import matches_action
from launch.substitutions import LaunchConfiguration, TextSubstitution
from launch_ros.actions import LifecycleNode
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from lifecycle_msgs.msg import Transition
import lifecycle_msgs.msg


def generate_launch_description():
    # Declare launch arguments
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation time'
    )
    backend_type_arg = DeclareLaunchArgument(
        'backend_type',
        default_value='ekf',
        description='Backend type to use: ekf or pose_graph'
    )
    
    map_frame_arg = DeclareLaunchArgument(
        'map_frame',
        default_value='map',
        description='Map frame name'
    )
    
    base_link_frame_arg = DeclareLaunchArgument(
        'base_link_frame',
        default_value='base_link',
        description='Base link frame name'
    )
    
    auto_start_arg = DeclareLaunchArgument(
        'auto_start',
        default_value='true',
        description='Automatically configure and activate the node'
    )
    gps_topic_arg = DeclareLaunchArgument(
        'gps_topic',
        default_value='/gps/fix',
        description='Topic name for GPS data'
    )
    imu_topic_arg = DeclareLaunchArgument(
        'imu_topic',
        default_value='/imu/data',
        description='Topic name for IMU data'
    )
    odom_topic_arg = DeclareLaunchArgument(
        'odom_topic',
        default_value='/odom',
        description='Topic name for odometry data (pose graph only)'
    )
    
    # Create the localization lifecycle node
    localization_node = LifecycleNode(
        package='agmd_sf',
        executable='localization_node_exe',
        name='localization_node',
        namespace='',
        remappings=[
            ('/gps', LaunchConfiguration('gps_topic')),
            ('/imu/data', LaunchConfiguration('imu_topic')),
            ('/odom', LaunchConfiguration('odom_topic'))
        ],
        parameters=[{
            'backend_type': LaunchConfiguration('backend_type'),
            'map_frame': LaunchConfiguration('map_frame'),
            'base_link_frame': LaunchConfiguration('base_link_frame'),
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            "backend_type": LaunchConfiguration('backend_type'),
        }],
        output='screen',
    )
    
    # Automatically configure the node when auto_start is true
    configure_event = EmitEvent(
        event=ChangeState(
            lifecycle_node_matcher=matches_action(localization_node),
            transition_id=Transition.TRANSITION_CONFIGURE,
        ),
        condition=IfCondition(LaunchConfiguration('auto_start'))
    )
    
    # When the node reaches the 'inactive' state, automatically activate it
    activate_event = RegisterEventHandler(
        OnStateTransition(
            target_lifecycle_node=localization_node,
            goal_state='inactive',
            entities=[
                EmitEvent(
                    event=ChangeState(
                        lifecycle_node_matcher=matches_action(localization_node),
                        transition_id=Transition.TRANSITION_ACTIVATE,
                    ),
                ),
            ],
        ),
        condition=IfCondition(LaunchConfiguration('auto_start'))
    )
    
    return LaunchDescription([
        use_sim_time_arg,
        backend_type_arg,
        map_frame_arg,
        base_link_frame_arg,
        auto_start_arg,
        gps_topic_arg,
        imu_topic_arg,
        odom_topic_arg,
        localization_node,
        configure_event,
        activate_event,
    ])
