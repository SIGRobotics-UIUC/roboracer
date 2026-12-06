class Parameter:
    def __init__(self, name, value=None): self.name=name; self.value=value
    def get_parameter_value(self):
        v=self.value
        class PV: pass
        pv=PV(); pv.double_value=float(v) if isinstance(v,(int,float)) and not isinstance(v,bool) else 0.0
        pv.integer_value=v; pv.string_value=v; pv.bool_value=v
        return pv
