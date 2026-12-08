import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command
from launch_ros.actions import Node
from launch.substitutions import Command, FindExecutable, PathJoinSubstitution
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():
    
    pkg_name = "gazebo_pkg"
    urdf_file_name = "robot.urdf"
    world_file_name = "wold.sdf"
    pkg_share = get_package_share_directory(pkg_name)
    urdf_path = os.path.join(pkg_share, "urdf", urdf_file_name)
    world_path = os.path.join(pkg_share, "worlds", world_file_name)
    robot_description = ParameterValue(
    Command([FindExecutable(name="xacro"), " ", urdf_path]),
    value_type=str,
)

  
    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[
            {"robot_description": robot_description, "use_sim_time": True}
        ],
    )

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("ros_gz_sim"),
                "launch",
                "gz_sim.launch.py",
            )
        ),
      
        launch_arguments={"gz_args": f"-r {world_path}"}.items(),
    )

   
    spawn_entity_node = Node(
        package="ros_gz_sim",
        executable="create",
        arguments=[
            "-name",
            "example_bot",
            "-topic",
            "robot_description",
            "-z",
            "0.5",  
        ],
        output="screen",
    )

    
    gz_bridge_node = Node(

         package="ros_gz_bridge"
      ,

        executable="parameter_bridge"
,

        arguments=[
            "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"
              ,
            "/tf@tf2_msgs/msg/TFMessage@gz.msgs.Pose_V",

          "/joint_states@sensor_msgs/msg/JointState@gz.msgs.Model"
           ,
            "/scan@sensor_msgs/msg/LaserScan@gz.msgs.LaserScan", 

           "/imu@sensor_msgs/msg/Imu[gz.msgs.IMU" 
            
              ,
           "/cmd_vel@geometry_msgs/msg/Twist@gz.msgs.Twist" ,
           
          
            ],
        output="screen"
           , 

        parameters=[{'use_sim_time': True}],) 
    
    encoder_imu_node=Node(
       package='my_pkg3' ,
       executable='encoder_imu_tracker3' , 
       parameters=[{'use_sim_time': True}] ,

    ) 
    mapping_node=Node( 
        package='my_pkg3' , 
        executable='mapping3' ,
        parameters=[{'use_sim_time': True}],
    )
    
    
    return LaunchDescription(
        [
            robot_state_publisher_node,
            gz_sim,
            spawn_entity_node,
            gz_bridge_node,
            encoder_imu_node,
            mapping_node ,
            
        ]
    )