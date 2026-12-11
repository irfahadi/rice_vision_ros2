"""Launch eksperimen perangkat nyata: kamera + klasifikasi + sink bridge + agent + adapter myAGV.

Memuat config/params.yaml lalu config/params_experiment.yaml (override), dan menjalankan
agv_mission_bridge_node dengan config/area_map.yaml. Lihat PANDUAN_EKSPERIMEN_PERANGKAT_NYATA.md
di repo tesis.

  ros2 launch rice_vision experiment_mission.launch.py
  ros2 launch rice_vision experiment_mission.launch.py vision_type:=onnx area_map_file:=/path/area_map.yaml
  # myAGV + myCobot belum dipakai: executor simulasi (paket mycobot_280_pi_scanner) jalan di Jetson ini
  ros2 launch rice_vision experiment_mission.launch.py agv_sim:=true
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def _agv_sim(context, *args, **kwargs):
    """agv_sim:=true -> agv_executor_node mode simulasi (lengan + basis) di mesin yang sama."""
    if LaunchConfiguration('agv_sim').perform(context).lower() not in ('true', '1', 'yes'):
        return []
    try:
        share = get_package_share_directory('mycobot_280_pi_scanner')
    except Exception:  # PackageNotFoundError
        return [LogInfo(msg='[agv_sim] paket mycobot_280_pi_scanner belum di-build di workspace ini: '
                            'clone ke ~/ros2_ws/src lalu colcon build. Executor simulasi TIDAK jalan.')]
    cfg = os.path.join(share, 'config', 'agv_executor.yaml')
    return [
        LogInfo(msg='[agv_sim] myAGV + myCobot DISIMULASIKAN di Jetson (arm_mode=sim, base_mode=sim)'),
        Node(package='mycobot_280_pi_scanner', executable='agv_executor_node', name='agv_executor_node',
             output='screen',
             parameters=[cfg, {'arm_mode': 'sim', 'base_mode': 'sim',
                               'robot_id': LaunchConfiguration('robot_id')}]),
    ]


def generate_launch_description():
    share = get_package_share_directory('rice_vision')
    base = os.path.join(share, 'config', 'params.yaml')
    exp = os.path.join(share, 'config', 'params_experiment.yaml')
    default_map = os.path.join(share, 'config', 'area_map.yaml')
    default_onnx = os.path.join(share, 'models', 'models_bibit_padi.onnx')
    params = [base, exp]

    def vis(kind):
        return IfCondition(PythonExpression(["'", LaunchConfiguration('vision_type'), f"' == '{kind}'"]))

    model = {'model_path': PythonExpression(["'", LaunchConfiguration('model_path'), "' or '", default_onnx, "'"])}

    return LaunchDescription([
        DeclareLaunchArgument('vision_type', default_value='trt', description='trt | onnx'),
        DeclareLaunchArgument('model_path', default_value=''),
        DeclareLaunchArgument('camera_id', default_value='0'),
        DeclareLaunchArgument('area_map_file', default_value=default_map),
        DeclareLaunchArgument('robot_id', default_value='RB01'),
        DeclareLaunchArgument('greenhouse_id', default_value='GH01'),
        DeclareLaunchArgument('agv_sim', default_value='false',
                              description='true = executor myAGV/myCobot simulasi di mesin ini'),
        OpaqueFunction(function=_agv_sim),

        Node(package='rice_vision', executable='camera_node', name='camera_node', output='screen',
             parameters=params + [{'camera_id': LaunchConfiguration('camera_id')}]),
        Node(package='rice_vision', executable='classifier_trt_node', name='classifier_trt_node',
             output='screen', condition=vis('trt'), parameters=params + [model]),
        Node(package='rice_vision', executable='classifier_onnx_node', name='classifier_onnx_node',
             output='screen', condition=vis('onnx'), parameters=params + [model]),
        Node(package='rice_vision', executable='sink_bridge_node', name='sink_bridge_node',
             output='screen',
             parameters=params + [{'greenhouse_id': LaunchConfiguration('greenhouse_id'),
                                   'robot_id': LaunchConfiguration('robot_id')}]),
        Node(package='rice_vision', executable='collaboration_agent_node',
             name='collaboration_agent_node', output='screen',
             parameters=params + [{'robot_id': LaunchConfiguration('robot_id'),
                                   'greenhouse_id': LaunchConfiguration('greenhouse_id')}]),
        Node(package='rice_vision', executable='agv_mission_bridge_node',
             name='agv_mission_bridge_node', output='screen',
             parameters=params + [{'area_map_file': LaunchConfiguration('area_map_file')}]),
    ])
