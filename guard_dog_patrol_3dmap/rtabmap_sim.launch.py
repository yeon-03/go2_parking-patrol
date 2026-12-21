from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def setup(ctx):
    mode = LaunchConfiguration("mode").perform(ctx); db = LaunchConfiguration("db").perform(ctx)
    voxel = LaunchConfiguration("voxel").perform(ctx)
    cloud = LaunchConfiguration("cloud").perform(ctx); asm = float(LaunchConfiguration("assemble").perform(ctx))
    f3 = LaunchConfiguration("f3dof").perform(ctx); refine = LaunchConfiguration("refine").perform(ctx)
    icp = {
        "Reg/Strategy": "1", "Reg/Force3DoF": f3,
        "Icp/PointToPlane": "true", "Icp/Iterations": "10", "Icp/VoxelSize": voxel, "Icp/Epsilon": "0.001",
        "Icp/PointToPlaneK": "20", "Icp/PointToPlaneRadius": "0", "Icp/MaxTranslation": "2",
        "Icp/MaxCorrespondenceDistance": "1.0", "Icp/Strategy": "1", "Icp/OutlierRatio": "0.7",
        "Icp/RangeMin": "0.3", "Icp/CorrespondenceRatio": "0.1",
    }
    slam = dict(icp, **{
        "frame_id": "base_link", "subscribe_depth": False, "subscribe_rgb": False, "subscribe_scan_cloud": True,
        "approx_sync": True, "qos": 2, "database_path": db, "wait_for_transform": 0.3,
        "RGBD/LinearUpdate": "0.2", "RGBD/AngularUpdate": "0.1",
        "RGBD/NeighborLinkRefining": refine, "RGBD/ProximityBySpace": "true",
        "RGBD/ProximityMaxGraphDepth": "0", "RGBD/ProximityPathMaxNeighbors": "1", "RGBD/ProximityOdomGuess": "true",
        "RGBD/LocalRadius": "5", "RGBD/OptimizeMaxError": "3",
        "Mem/NotLinkedNodesKept": "false", "Mem/STMSize": "30", "Mem/LaserScanNormalK": "20",
        "RGBD/CreateOccupancyGrid": "false",
    })
    nodes = [Node(package="tf2_ros", executable="static_transform_publisher",
                  arguments=["--x", "0.28945", "--z", "-0.046825", "--pitch", "2.8782",
                             "--frame-id", "base_link", "--child-frame-id", "utlidar_lidar"])]
    if asm > 0:
        nodes.append(Node(package="rtabmap_util", executable="point_cloud_assembler", output="screen",
                          parameters=[{"assembling_time": asm, "fixed_frame_id": "odom", "frame_id": "base_link",
                                       "voxel_size": 0.05, "qos": 2, "wait_for_transform_duration": 0.3}],
                          remappings=[("cloud", cloud), ("assembled_cloud", "/sim/assembled")]))
        cloud = "/sim/assembled"
    if mode == "icp":
        nodes.append(Node(package="rtabmap_odom", executable="icp_odometry", output="screen",
                          parameters=[dict(icp, **{"frame_id": "base_link", "odom_frame_id": "odom_icp", "guess_frame_id": "odom",
                                                   "qos": 2, "wait_for_transform": 0.3, "publish_tf": True,
                                                   "Odom/ScanKeyFrameThr": "0.4", "OdomF2M/ScanSubtractRadius": voxel,
                                                   "OdomF2M/ScanMaxSize": "15000", "OdomF2M/BundleAdjustment": "false",
                                                   "Icp/CorrespondenceRatio": "0.01"})],
                          remappings=[("scan_cloud", cloud), ("odom", "/odom_icp")]))
        nodes.append(Node(package="rtabmap_slam", executable="rtabmap", output="screen", arguments=["-d"],
                          parameters=[dict(slam, **{"subscribe_odom_info": True, "odom_frame_id": ""})],
                          remappings=[("scan_cloud", cloud), ("odom", "/odom_icp")]))
    else:
        nodes.append(Node(package="rtabmap_slam", executable="rtabmap", output="screen", arguments=["-d"],
                          parameters=[dict(slam, **{"odom_frame_id": "odom", "subscribe_odom_info": False})],
                          remappings=[("scan_cloud", cloud)]))
    return nodes

def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("mode", default_value="odom"),
        DeclareLaunchArgument("db", default_value="/tmp/garage_sim.db"),
        DeclareLaunchArgument("voxel", default_value="0.1"),
        DeclareLaunchArgument("cloud", default_value="/utlidar/cloud"),
        DeclareLaunchArgument("assemble", default_value="0"),
        DeclareLaunchArgument("f3dof", default_value="false"),
        DeclareLaunchArgument("refine", default_value="true"),
        OpaqueFunction(function=setup),
    ])
