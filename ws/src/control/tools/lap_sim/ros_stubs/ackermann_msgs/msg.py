class AckermannDrive:
    def __init__(self): self.speed=0.; self.steering_angle=0.
class _H:
    def __init__(self): self.stamp=None; self.frame_id=''
class AckermannDriveStamped:
    def __init__(self): self.header=_H(); self.drive=AckermannDrive()
