# Copyright (c) 2021 Stogl Robotics Consulting UG (haftungsbeschränkt)
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are met:
#
#    * Redistributions of source code must retain the above copyright
#      notice, this list of conditions and the following disclaimer.
#
#    * Redistributions in binary form must reproduce the above copyright
#      notice, this list of conditions and the following disclaimer in the
#      documentation and/or other materials provided with the distribution.
#
#    * Neither the name of the {copyright_holder} nor the names of its
#      contributors may be used to endorse or promote products derived from
#      this software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
# AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
# IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
# ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
# LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
# CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
# SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
# INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
# CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
# ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.
#
# Author: Denis Stogl

import os
from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
)

from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch_ros.parameter_descriptions import ParameterFile


def launch_setup(context, *args, **kwargs):
    
    # Initialize Arguments
    ur_type = LaunchConfiguration("ur_type")
    safety_limits = LaunchConfiguration("safety_limits")
    safety_pos_margin = LaunchConfiguration("safety_pos_margin")
    safety_k_position = LaunchConfiguration("safety_k_position")

    # General arguments
    tf_prefix = LaunchConfiguration("tf_prefix")
    use_fake_hardware = LaunchConfiguration("use_fake_hardware")
    runtime_config_package = LaunchConfiguration("runtime_config_package")
    description_package = LaunchConfiguration("description_package")
    description_file = LaunchConfiguration("description_file")
    controllers_file = LaunchConfiguration("controllers_file")
    initial_joint_controller = LaunchConfiguration("initial_joint_controller")
    launch_rviz = LaunchConfiguration("launch_rviz")
    visual_params = PathJoinSubstitution([FindPackageShare(description_package), "config", "visual_parameters.yaml"])
    
    initial_joint_controllers = PathJoinSubstitution(
        [FindPackageShare(runtime_config_package), "config", controllers_file]
    )

    rviz_config_file = PathJoinSubstitution(
        [FindPackageShare("assignment1"), "rviz", "view_robot.rviz"]
    )


    # Combine the robot and gripper description commands into one
    #combined_description_content = Command(
    #    [
    #        PathJoinSubstitution([FindExecutable(name="xacro")]),
    #        " ",
    #        PathJoinSubstitution([FindPackageShare(description_package), "urdf", description_file]),
    #        " ",
    #        "name:=ur ",
    #        "tf_prefix:=",
    #        tf_prefix,
    #        " ",
    #        "ur_type:=ur5e ",
    #        "safety_limits:=",
    #        safety_limits,
    #        " ",
    #        "safety_pos_margin:=",
    #        safety_pos_margin,
    #        " ",
    #        "safety_k_position:=",
    #        safety_k_position,
    #        " ",
    #        "sim_ignition:=true ",
    #        "simulation_controllers:=",
    #        initial_joint_controllers,
    #    ]
    #)

    # Create the combined robot description
    #robot_description = {"robot_description": combined_description_content}
    
    trajectory = Node(
        package="assignment1",
        executable="trajectory",
        output="screen",)
    
    #robot_state_publisher_node = Node(
    #    package="robot_state_publisher",
    #    executable="robot_state_publisher",
    #    output="both",
    #    parameters=[{"use_sim_time": True}, robot_description],
    #)

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="log",
        arguments=["-d", rviz_config_file, "-f", "world"],
    )

    #joint_state_broadcaster = Node(
    #    package="controller_manager",
    #    executable="spawner",
    #    arguments=["joint_state_broadcaster", "--controller-manager", "/controller_manager"],
    #)

    #ur_joint_controller = Node(
    #    package="controller_manager",
    #    executable="spawner",
    #    arguments=["joint_trajectory_controller", "--controller-manager", "/controller_manager"],
    #)

    tf_gripper = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        arguments=["0", "0", "0.175", "0", "-1.5707963267948970", "0", "wrist_3_link", "gripper_pick"],)
    
    ur_bringup_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([FindPackageShare("demo1"), "/launch/ur_control.launch.py"]),
        launch_arguments={
            "robot_ip": "172.22.22.2",
            "ur_type": "ur5e",
            "launch_rviz": "true",
            "headless_mode": "true",
            "runtime_config_package": "asbr_description",
            "controllers_file": "controllers.yaml",
            "description_package": "asbr_description",
            "description_file": "asbr.urdf.xacro",
            "initial_joint_controller": "joint_trajectory_controller",
            "runtime_config_package": "demo1"
            
        }.items()
    )

    nodes_to_start = [
        #robot_state_publisher_node,
        trajectory,
        #joint_state_broadcaster,
        #ur_joint_controller,
        tf_gripper,
        ur_bringup_launch,
        rviz_node,
    ]

    return nodes_to_start


def generate_launch_description():
    # Declarations
    declared_arguments = [
        DeclareLaunchArgument(
            "ur_type",
            default_value="ur5e", 
            description="Type/Series of used Robot",
        ),
        DeclareLaunchArgument(
            "safety_limits", 
            default_value="true",
            description="Enable the safety limits controller if true",
        ), 
        DeclareLaunchArgument(
            "safety_pos_margin",
            default_value="0.15",
            description="The margin to lower and upper limits in the safety controller.",
        ),
        DeclareLaunchArgument(
            "safety_k_position",
            default_value="20",
            description="k-position factor in the safety controller.",
        ),
        DeclareLaunchArgument(
            "runtime_config_package",
            #default_value="ur_bringup",
            default_value="asbr_description",
            description="Package with the controller's configuration in 'config' folder. The package can be ur_robot_driver but I copied it because I want to include the gripper",
        ),
        DeclareLaunchArgument(
            "controllers_file",
            default_value="ur_controllers.yaml",
            description="YAML file with the conroller's configuration.",
        ),
        DeclareLaunchArgument(
            "description_package",
            #default_value="ur_description",
            default_value="asbr_description",
            description="Description package with custom/default robot URDF/XACRO files.",
        ),
        DeclareLaunchArgument(
            "description_file",
            #default_value="ur_macro.xacro",
            default_value="asbr.urdf.xacro",
            description="The URDF/XACRO description file with the robot.",
        ),
    ]

    return LaunchDescription(declared_arguments + [OpaqueFunction(function=launch_setup)])
