# Nav2 栈本体
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node, SetParameter
from launch_ros.substitutions import FindPackageShare
from robot_utils_py.names import topics


# 三个参数：要加载的 YAML 参数文件列表  是否启动这一组节点 启动 Nav2 节点之前，要先执行的动作
def create_navigation_group(parameters, condition, leading_actions=None):
    use_sim_time = LaunchConfiguration("use_sim_time")
    autostart = LaunchConfiguration("autostart")
    log_level = LaunchConfiguration("log_level")
    # 依次启动四个 Nav2 核心节点，以及一个生命周期管理节点。
    lifecycle_nodes = [
        # 局部路径控制：根据路径和机器人状态计算速度指令。
        "controller_server",
        # 全局路径规划：计算从当前位置到目标位置的路径。
        "planner_server",
        # 执行旋转、倒车等恢复或辅助行为，也可以输出速度指令。
        "behavior_server",
        # 行为树导航器 负责组织导航任务流程，例如规划、控制、恢复行为等。
        "bt_navigator",
    ]
    remappings = [("/tf", "tf"), ("/tf_static", "tf_static")]
    actions = []
    if leading_actions is not None:
        actions.extend(leading_actions)
    actions.extend(
        [
            SetParameter("use_sim_time", use_sim_time),
            Node(
                package="nav2_controller",
                executable="controller_server",
                output="screen",
                parameters=parameters,
                arguments=["--ros-args", "--log-level", log_level],
                remappings=remappings + [("cmd_vel", topics.kNav2CmdVel)],
            ),
            Node(
                package="nav2_planner",
                executable="planner_server",
                name="planner_server",
                output="screen",
                parameters=parameters,
                arguments=["--ros-args", "--log-level", log_level],
                remappings=remappings,
            ),
            Node(
                package="nav2_behaviors",
                executable="behavior_server",
                name="behavior_server",
                output="screen",
                parameters=parameters,
                arguments=["--ros-args", "--log-level", log_level],
                remappings=remappings + [("cmd_vel", topics.kNav2CmdVel)],
            ),
            Node(
                package="nav2_bt_navigator",
                executable="bt_navigator",
                name="bt_navigator",
                output="screen",
                parameters=parameters,
                arguments=["--ros-args", "--log-level", log_level],
                remappings=remappings,
            ),
            # 管理上面四个节点的生命周期，负责按配置激活和管理它们。
            Node(
                package="nav2_lifecycle_manager",
                executable="lifecycle_manager",
                name="lifecycle_manager_navigation",
                output="screen",
                arguments=["--ros-args", "--log-level", log_level],
                parameters=[
                    {"autostart": autostart},
                    {"node_names": lifecycle_nodes},
                ],
            ),
        ]
    )
    return GroupAction(condition=condition, actions=actions)


def generate_launch_description():
    # 声明参数
    params_file = LaunchConfiguration("params_file")
    use_sim_time = LaunchConfiguration("use_sim_time")
    autostart = LaunchConfiguration("autostart")
    log_level = LaunchConfiguration("log_level")
    # use_zone_filters：是否启用区域过滤器？
    # false 普通 Nav2 模式 不启动区域过滤器，直接启动 Nav2 节点。
    # true  区域过滤模式 先启动区域过滤器相关 launch，再启动 Nav2 节点。
    use_zone_filters = LaunchConfiguration("use_zone_filters")
    zone_filter_params_file = LaunchConfiguration("zone_filter_params_file")
    footprint_file = LaunchConfiguration("footprint_file")
    zone_filters_launch = PathJoinSubstitution(
        [FindPackageShare("robot_navigation"), "launch", "zone_filters.launch.py"]
    )
    default_zone_filter_params = PathJoinSubstitution(
        [
            FindPackageShare("robot_navigation"),
            "maps",
            "filters",
            "indoor_room_nav2_costmap_filters.yaml",
        ]
    )
    default_footprint_file = PathJoinSubstitution(
        [FindPackageShare("robot_navigation"), "config", "robot_footprint.yaml"]
    )
    # 区域过滤器启动动作
    zone_filter_actions = [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(zone_filters_launch),
            launch_arguments={
                "use_sim_time": use_sim_time,
                "autostart": autostart,
                "log_level": log_level,
            }.items(),
        )
    ]

    return LaunchDescription(
        [
            SetEnvironmentVariable("RCUTILS_LOGGING_BUFFERED_STREAM", "1"),
            DeclareLaunchArgument("params_file"),
            DeclareLaunchArgument("use_sim_time", default_value="false"),
            DeclareLaunchArgument("autostart", default_value="true"),
            DeclareLaunchArgument("log_level", default_value="info"),
            DeclareLaunchArgument("use_zone_filters", default_value="false"),
            DeclareLaunchArgument(
                "zone_filter_params_file", default_value=default_zone_filter_params
            ),
            DeclareLaunchArgument("footprint_file", default_value=default_footprint_file),
            create_navigation_group(
                [params_file, footprint_file], UnlessCondition(use_zone_filters)
            ),
            create_navigation_group(
                [params_file, zone_filter_params_file, footprint_file],
                IfCondition(use_zone_filters),
                zone_filter_actions,
            ),
        ]
    )
