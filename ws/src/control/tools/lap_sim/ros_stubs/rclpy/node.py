from rclpy.parameter import Parameter
class _Log:
    def __getattr__(self, k): return lambda *a, **kw: None
class _Clock:
    def now(self):
        class T:
            def to_msg(s): return None
        return T()
class _Pub:
    def __init__(self): self.msgs=[]
    def publish(self, m): self.msgs.append(m)
class Node:
    def __init__(self, name, parameter_overrides=None):
        self._ov={p.name:p.value for p in (parameter_overrides or [])}; self._p={}
    def declare_parameter(self, name, value=None, descriptor=None):
        p=Parameter(name, self._ov.get(name, value)); self._p[name]=p; return p
    def declare_parameters(self, namespace, parameters):
        return [self.declare_parameter(n, v) for n, v, *_ in parameters]
    def get_parameter(self, name): return self._p[name]
    def create_subscription(self, *a, **k): return None
    def create_publisher(self, *a, **k): return _Pub()
    def get_logger(self): return _Log()
    def get_clock(self): return _Clock()
    def destroy_node(self): pass
