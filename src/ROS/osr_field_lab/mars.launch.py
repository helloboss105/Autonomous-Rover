import tempfile
from pathlib import Path
import xml.etree.ElementTree as ET
import yaml, xacro
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler, TimerAction
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

def setup(ctx):
    mode=LaunchConfiguration('mode').perform(ctx)
    d=Path(share('osr_field_lab'))
    g=Path(share('osr_gazebo'))
    tmp=Path(tempfile.mkdtemp(prefix='osr_'))
    root=ET.fromstring(xacro.process_file(str(g/'urdf/osr.urdf.xacro')).toxml())
    for old in root.findall("gazebo[@reference='imu_link']")+root.findall('transmission'):
        root.remove(old)
    root.extend(ET.parse(d/'sensors.xml').getroot())
    control=root.find('ros2_control')
    for j in control.findall('joint'):
        if j.find("command_interface[@name='position']") is not None:
            for child in j.findall("command_interface[@name='velocity']"):
                j.remove(child)
    cfg=yaml.safe_load((g/'config/controller_velocity.yaml').read_text())
    cfg['servo_controller']['ros__parameters']['command_interfaces']=['position']
    cfg['wheel_controller']['ros__parameters'].pop('command_interfaces',None)
    (tmp/'control.yaml').write_text(yaml.safe_dump(cfg))
    root.find(".//plugin[@name='gazebo_ros2_control']/parameters").text=str(tmp/'control.yaml')
    desc=ParameterValue(ET.tostring(root,encoding='unicode'),value_type=str)
    def node(pkg,exe,args=None,params=None,**kwargs):
        return Node(package=pkg,executable=exe,output='screen',arguments=args or [],
                    parameters=[{'use_sim_time':True}]+(params or []),**kwargs)
    def include(pkg,name,**kwargs):
        return IncludeLaunchDescription(PythonLaunchDescriptionSource(str(Path(share(pkg))/'launch'/name)),launch_arguments=kwargs.items())
    spawn=node('gazebo_ros','spawn_entity.py',['-topic','robot_description','-entity','rover','-z','0.045','-timeout','120'])
    actions=[include('gazebo_ros','gazebo.launch.py',world=str(d/'mars.world')),
        node('robot_state_publisher','robot_state_publisher',params=[{'robot_description':desc}]),
        node('osr_control','rover',name='rover',params=[str(Path(share('osr_bringup'))/'config/osr_params.yaml'),{'enable_odometry':False,'publish_transform':False}],remappings=[('/cmd_vel','/rover/drive')]),
        node('osr_gazebo','gazebo_command_adapter.py'),
        node('osr_field_lab','motion.py',params=[{'mode':mode}]),
        RegisterEventHandler(OnProcessExit(target_action=spawn,on_exit=[
            node('controller_manager','spawner',[c,'--controller-manager-timeout','120']) for c in
            ('joint_state_broadcaster','wheel_controller','servo_controller')])),spawn]
    if mode!='manual':
        actions.append(include('slam_toolbox','online_async_launch.py',use_sim_time='true'))
    if mode=='nav':
        config=yaml.safe_load((Path(share('nav2_bringup'))/'params/nav2_params.yaml').read_text())
        for key in ['local_costmap','global_costmap']:
            p=config[key][key]['ros__parameters']
            p.update(robot_base_frame='base_footprint',robot_radius=.55,
                     plugins=(['static_layer'] if key=='global_costmap' else [])+['obstacle_layer','inflation_layer'])
            p['static_layer']={'plugin':'nav2_costmap_2d::StaticLayer','map_topic':'/prior_map','map_subscribe_transient_local':True}
            p['obstacle_layer']={'plugin':'nav2_costmap_2d::ObstacleLayer','observation_sources':'scan','scan':dict(topic='/scan',data_type='LaserScan',clearing=True,marking=True,obstacle_max_range=5.0,raytrace_max_range=7.0,inf_is_valid=True)}
            p['inflation_layer'].update(inflation_radius=.85,cost_scaling_factor=4.)
        ctrl=config['controller_server']['ros__parameters']
        ctrl['FollowPath'].update(max_vel_x=.28,max_speed_xy=.28,max_vel_theta=.5,min_vel_x=0.)
        config['velocity_smoother']['ros__parameters'].update(max_velocity=[.28,0.,.5],min_velocity=[-.18,0.,-.5])
        (tmp/'nav.yaml').write_text(yaml.safe_dump(config))
        actions.extend([node('nav2_map_server','map_server',name='prior_server',params=[dict(yaml_filename=str(d/'prior.yaml'),topic_name='prior_map',frame_id='map')]),
          node('nav2_lifecycle_manager','lifecycle_manager',name='prior_manager',params=[dict(autostart=True,node_names=['prior_server'])]),
          TimerAction(period=12.,actions=[include('nav2_bringup','navigation_launch.py',use_sim_time='true',autostart='true',use_composition='False',params_file=str(tmp/'nav.yaml'))])])
    return actions

def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('mode',default_value='manual',choices=['manual','map','nav']),OpaqueFunction(function=setup)])
