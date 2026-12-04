from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from pathlib import Path
import xml.etree.ElementTree as ET


def make_launch(mode):
    def build(ctx):
        share=Path(get_package_share_directory('airprint'))
        ui=LaunchConfiguration('ui');view=LaunchConfiguration('rviz')
        fake=LaunchConfiguration('simulated_peer').perform(ctx).lower()=='true'
        nodes=[]
        if mode=='fixed' and not fake:
            for pkg,entry,settings in [
                ('ur_simulation_gz','ur_sim_control',dict(ur_type='ur5',gazebo_gui='false',launch_rviz='false',
                    description_file=str(share/'config/ur_print.urdf.xacro'),initial_joint_controller='joint_trajectory_controller')),
                ('ur_moveit_config','ur_moveit',dict(ur_type='ur5',use_sim_time='true',launch_rviz='false',launch_servo='false'))]:
                f=Path(get_package_share_directory(pkg))/'launch'/(entry+'.launch.py')
                nodes.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(str(f)),launch_arguments=settings.items()))
        if mode=='mobile' and not fake:
            from airprint.model import description
            nodes.append(Node(package='robot_state_publisher',executable='robot_state_publisher',
                              parameters=[{'robot_description':ET.tostring(description(),encoding='unicode')}]))
        params=dict(mode=mode,seed=int(LaunchConfiguration('seed').perform(ctx)),spawn_pose=LaunchConfiguration('spawn_pose').perform(ctx),
                    simulated_peer=fake,use_sim_time=mode=='fixed' and not fake)
        nodes.extend([Node(package='airprint',executable='server',parameters=[params],output='screen'),
                      Node(package='airprint',executable='operator',parameters=[{'mode':mode}],condition=IfCondition(ui)),
                      Node(package='rviz2',executable='rviz2',arguments=['-d',str(share/'config/airprint.rviz')],condition=IfCondition(view),
                           parameters=[{'use_sim_time':params['use_sim_time']}])])
        return nodes
    return LaunchDescription([DeclareLaunchArgument(k,default_value=v) for k,v in
        [('seed','0'),('spawn_pose',''),('ui','true'),('rviz','true'),('simulated_peer','false')]]+[OpaqueFunction(function=build)])
