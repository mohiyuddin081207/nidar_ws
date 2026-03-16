import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/home/mohiyuddin/nidar_ws/install/px4_nodes_pkg1'
