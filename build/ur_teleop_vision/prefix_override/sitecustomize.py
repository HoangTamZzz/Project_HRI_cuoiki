import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/home/hoangtam/ros2_ws/src/Project_cuoiki/install/ur_teleop_vision'
