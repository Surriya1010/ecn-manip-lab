from simple_launch import SimpleLauncher

def generate_launch_description():
    sl = SimpleLauncher()
    robot = sl.declare_arg('robot', default_value='kr16')
    rviz_cfg = sl.declare_arg('rviz_cfg')
    sl.robot_state_publisher('ecn_manip', robot + '.urdf', 'robots')
    sl.rviz(rviz_cfg)
    sl.node('ecn_manip', 'arm_bridge.py', 'simulation')
    return sl.launch_description()
