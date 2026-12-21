from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration as LC
from launch_ros.actions import Node
def setup(ctx):
    st = LC("sim").perform(ctx) == "true"; loc = LC("loc").perform(ctx) == "true"
    db = LC("db").perform(ctx); of = LC("odom_frame").perform(ctx)
    icp = {"Reg/Strategy": "1", "Reg/Force3DoF": "true", "Icp/PointToPlane": "true", "Icp/Iterations": "10", "Icp/VoxelSize": "0.1",
           "Icp/Epsilon": "0.001", "Icp/PointToPlaneK": "20", "Icp/PointToPlaneRadius": "0", "Icp/MaxTranslation": "2",
           "Icp/MaxCorrespondenceDistance": "1.0", "Icp/Strategy": "1", "Icp/OutlierRatio": "0.7", "Icp/RangeMin": "0.3",
           "Icp/CorrespondenceRatio": "0.1"}
    slam = dict(icp, **{"use_sim_time": st, "frame_id": "base_link", "odom_frame_id": of, "subscribe_depth": False, "subscribe_rgb": False,
        "subscribe_scan_cloud": True, "approx_sync": True, "qos": 2, "database_path": db, "wait_for_transform": 0.3,
        "RGBD/LinearUpdate": "0.2", "RGBD/AngularUpdate": "0.1", "RGBD/NeighborLinkRefining": "true", "RGBD/ProximityBySpace": "true",
        "RGBD/ProximityMaxGraphDepth": "0", "RGBD/ProximityPathMaxNeighbors": "1", "RGBD/ProximityOdomGuess": "true",
        "RGBD/LocalRadius": "5", "RGBD/OptimizeMaxError": "3", "Mem/NotLinkedNodesKept": "false", "Mem/STMSize": "30",
        "Mem/LaserScanNormalK": "20", "RGBD/CreateOccupancyGrid": "false"})
    if loc: slam.update({"Mem/IncrementalMemory": "false", "Mem/InitWMWithAllNodes": "true", "RGBD/OptimizeFromGraphEnd": "false"})
    return [Node(package="rtabmap_util", executable="point_cloud_assembler", output="screen",
                 parameters=[{"use_sim_time": st, "assembling_time": 1.0, "fixed_frame_id": of, "frame_id": "base_link",
                              "voxel_size": 0.05, "qos": 2, "wait_for_transform_duration": 0.3}],
                 remappings=[("cloud", "/utlidar/cloud_struct"), ("assembled_cloud", "/sim/assembled")]),
            Node(package="rtabmap_slam", executable="rtabmap", output="screen", arguments=([] if loc else ["-d"]), parameters=[slam],
                 remappings=[("scan_cloud", "/sim/assembled")])]
def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument("db", default_value="/tmp/x.db"), DeclareLaunchArgument("odom_frame", default_value="odom"), DeclareLaunchArgument("sim", default_value="true"), DeclareLaunchArgument("loc", default_value="false"),
                              OpaqueFunction(function=setup)])
