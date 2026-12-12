from sitecustomize import executable
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch.actions import OpaqueFunction, IncludeLaunchDescription, DeclareLaunchArgument, GroupAction
from launch import LaunchDescription, LaunchContext
from launch_ros.actions import Node, PushROSNamespace

cameras = [
    { "serial": 141222070808, "name": "d455_front", "has_imu": False, "infra": True, "color": True, "depth": True, "align_depth": False },
    { "serial": 349622073231, "name": "d455_back", "has_imu": False, "infra": False, "color": True, "depth": True, "align_depth": False },
    { "serial": 339222072367, "name": "d455_front", "has_imu": False, "infra": True, "color": True, "depth": True, "align_depth": False },
    { "serial": 939622074382, "name": "d455_back", "has_imu": True, "infra": True, "color": False, "depth": True, "align_depth": False },
]

def launch_setup(context: LaunchContext):
    camera_list = LaunchConfiguration("camera_list").perform(context).split(",")
    profile = LaunchConfiguration("profile").perform(context)

    tf_prefix = LaunchConfiguration("tf_prefix").perform(context)

    sim = LaunchConfiguration("sim")
    pointcloud = bool(LaunchConfiguration("pointcloud").perform(context))

    camera_list_full = [cameras[int(camera) - 1] for camera in camera_list]
    print(camera_list_full)

    launch_description = []

    for camera in camera_list_full:
        launch_description.append(IncludeLaunchDescription(
            launch_description_source=[FindPackageShare("lunabot_perception"), "/launch/cameras_single.launch"],
            launch_arguments={
                "camera_name": str(camera["name"]),
                "serial_no": f"'{camera["serial"]}'",
                "profile": profile,
                "tf_prefix": tf_prefix,
                "sim": sim,
                "infra": str(camera["infra"]).lower(),
                "color": str(camera["color"]).lower(),
                "depth": str(camera["depth"]).lower(),
                "align_depth": str(camera["align_depth"]).lower(),
                "imu": str(camera["has_imu"]).lower(),
            }.items()
        ))

    if pointcloud and len(camera_list_full) > 1:
        remappings = [(f"cloud{idx+1}", f"{camera["name"]}/points") for idx, camera in enumerate(camera_list_full)]
        remappings.append(("combined_cloud", "depth_combined_cloud"))
        launch_description.append(
            GroupAction(
                actions=[
                    Node(
                        package="rtabmap_util",
                        executable="point_cloud_aggregator",
                        name="point_cloud_aggregator",
                        respawn=True,
                        remappings=remappings,
                        parameters=[{
                            "count": len(camera_list_full),
                            "xyz_output": True,
                            "approx_sync": True,
                            "fixed_frame_id": f"{tf_prefix}base_link"
                        }],
                    )
                ]
            )
        )
    else:
        launch_description.append(
            Node(
                package="topic_tools",
                executable="relay",
                arguments=[f"{camera_list_full[0]["name"]}/points", "depth_combined_cloud"]
            )
        )

    return launch_description

def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("profile", default_value="960x540x60"),
        DeclareLaunchArgument("camera_list", default_value="1,2,3"),
        DeclareLaunchArgument("sim", default_value="false"),
        DeclareLaunchArgument("pointcloud", default_value="true"),
        DeclareLaunchArgument("tf_prefix", default_value=""),
        OpaqueFunction(function=launch_setup),
    ])
