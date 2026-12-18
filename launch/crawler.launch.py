"""Run the HDU bench with Gazebo Classic 11 and ROS 2 Humble."""
import os
from pathlib import Path
import tempfile

from ament_index_python.packages import get_package_prefix
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, OpaqueFunction,
                            RegisterEventHandler, Shutdown)
from launch.event_handlers import OnShutdown
from launch.substitutions import LaunchConfiguration

from hdu_crawler_sim.scene import make_world


def start(context):
    def arg(key):
        return LaunchConfiguration(key).perform(context)

    def flag(key):
        return arg(key).lower() in ('true', '1', 'yes', 'on')

    gui = flag('gui')
    overview = flag('overview')
    world_xml = make_world(
        course=arg('course'), gait=arg('gait'), cycles=int(arg('cycles')),
        period=float(arg('period')), pressure_kpa=float(arg('pressure_kpa')),
        grip_kpa=float(arg('grip_kpa')), delay=float(arg('delay')),
        sensors=flag('sensors'), camera=flag('camera'), overview=overview,
        animate=gui or overview or flag('camera'), fast=flag('fast'))
    with tempfile.NamedTemporaryFile(mode='w', prefix='hdu_', suffix='.world',
                                     delete=False, encoding='utf-8') as world:
        world.write(world_xml)

    def cleanup(context):
        Path(world.name).unlink(missing_ok=True)

    env = {
        'GAZEBO_MODEL_DATABASE_URI': '',
        'GAZEBO_PLUGIN_PATH': os.pathsep.join([
            str(Path(get_package_prefix('hdu_crawler_sim')) / 'lib'),
            str(Path(get_package_prefix('gazebo_ros')) / 'lib'),
            context.environment.get('GAZEBO_PLUGIN_PATH', '')])
    }
    args = ['--verbose'] if flag('verbose') else []
    server = ['gzserver', *args, '-s', 'libgazebo_ros_init.so', '-s', 'libgazebo_ros_factory.so']
    if flag('paused'):
        server.append('--pause')
    actions = [
        RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=cleanup)])),
        ExecuteProcess(cmd=server + [world.name], output='screen', additional_env=env,
                       on_exit=Shutdown(reason='Gazebo server exited'))]
    if gui:
        actions.append(ExecuteProcess(cmd=['gzclient', *args], output='screen', additional_env=env,
                                      on_exit=Shutdown(reason='Gazebo window closed')))
    return actions


def generate_launch_description():
    arg = DeclareLaunchArgument
    options = [
        arg('gait', default_value='forward', choices=['forward', 'left', 'right', 'reverse', 'idle']),
        arg('course', default_value='bench', choices=['bench', 'rubble']),
        arg('period', default_value='4.0', description='Seconds per cycle, 2 to 60'),
        arg('cycles', default_value='4', description='Number of cycles or 0 for continuous'),
        arg('pressure_kpa', default_value='21.0', description='Bellows supply in kPa, 0 to 25'),
        arg('grip_kpa', default_value='40.0', description='Gripper supply in kPa, 0 to 40'),
        arg('delay', default_value='3.0', description='Simulated seconds before first cycle')]
    for key, default, help_text in [
        ('gui', 'true', 'Open the Gazebo Classic 3D window'),
        ('sensors', 'true', 'Enable 2D LiDAR and IMU'),
        ('camera', 'false', 'Enable head camera, requires sensors and OpenGL'),
        ('overview', 'false', 'Enable external bench camera, requires OpenGL'),
        ('paused', 'false', 'Start physics paused'),
        ('fast', 'false', 'Do not limit physics to real time'),
        ('verbose', 'false', 'Print Gazebo diagnostics')]:
        options.append(arg(key, default_value=default, description=help_text,
                           choices=['true', 'false']))
    return LaunchDescription([*options, OpaqueFunction(function=start)])
