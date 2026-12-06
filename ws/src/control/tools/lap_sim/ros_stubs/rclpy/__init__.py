"""Stand-in for rclpy: just enough for the lap simulator and the unit tests to import the nodes without ROS."""
def init(args=None, **kwargs): pass
def shutdown(): pass
def try_shutdown(): pass
def ok(): return True
def spin(node): pass
def spin_once(node, timeout_sec=None): pass
