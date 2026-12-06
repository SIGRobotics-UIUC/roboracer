"""Minimal 2D closed-loop lap simulator for the gap followers, no ROS or AutoDRIVE needed.

An occupancy map (map.yaml + map.pgm), a raycast 270 deg LiDAR (1081 beams, like the UST-10LX) and a kinematic
bicycle model with the car's wheelbase and steering lock. It imports the real node classes with rclpy and the
message packages replaced by tiny stand-ins (ros_stubs/), feeds them scans and reports laps, crashes and stops,
and the command's flicker: stop/go (switches between zero and nonzero speed) and max|dsteer| (the largest
steering change from one command to the next).

    python3 ws/src/control/tools/lap_sim/sim.py --track ws/tracks/porto_odom_trial --node ftg --speed 1.0
    python3 ... --junk body           # car chassis at the scan edges, below range_min
    python3 ... --junk self --range_min 0.02   # the car's Wi-Fi antennas: 0.07 m at +107..111 deg, above the
                                               # car driver's range_min (0.02 m); filtered by min_valid_range
    python3 ... --obstacle 120        # 0.3 m box on the centerline at waypoint 120 (--obs_off to shift it)
    python3 ... --obstacle 120 --junk dark     # a dark or glossy box: it returns no echo
    python3 ... --echo_max 4          # no echo from walls beyond 4 m; any no-echo beam reads 65.533, as on the car
    python3 ... --param bubble_scale=3.0

Limits: no tyre slip or motor dynamics (speeds above ~2 m/s are optimistic), no LiDAR latency, and the track
is the map, not the real room. A clean run here is necessary, not sufficient.
"""
import os, sys, argparse, numpy as np, yaml
from PIL import Image

ap = argparse.ArgumentParser()
ap.add_argument('--track', required=True)
ap.add_argument('--node', choices=['ftg', 'disp']); ap.add_argument('--speed', type=float, default=1.0)
ap.add_argument('--time', type=float, default=120.0); ap.add_argument('--reverse', action='store_true')
ap.add_argument('--noise', type=float, default=0.0); ap.add_argument('--start', type=int, default=0)
ap.add_argument('--steer_lag', type=float, default=0.0)  # first-order steering time constant, s
ap.add_argument('--range_min', type=float, default=0.06)  # the scan's range_min, m; the car's driver reports 0.02
ap.add_argument('--echo_max', type=float, default=np.inf)  # m; beams beyond it, or with no hit, read NO_ECHO (else inf)
ap.add_argument('--trace'); ap.add_argument('--param', action='append', default=[]); ap.add_argument('--junk', default=''); ap.add_argument('--obstacle', type=int, default=-1); ap.add_argument('--obs_off', type=float, default=0.0)
a = ap.parse_args()
assert 'dark' not in a.junk or a.obstacle >= 0, '--junk dark needs --obstacle'
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [os.path.join(HERE, 'ros_stubs'), os.path.join(HERE, '..', '..')]   # stubs, then the control package
from rclpy.parameter import Parameter
from sensor_msgs.msg import LaserScan

meta = yaml.safe_load(open(f'{a.track}/map.yaml'))
img = np.array(Image.open(f"{a.track}/{meta['image']}"))
res, ox, oy = meta['resolution'], meta['origin'][0], meta['origin'][1]
free = img > 250              # trinary map: 254 free, 205 unknown, 0 occupied -> unknown counts as wall
H, W = free.shape
def cell(x, y):   # map row, column
    return H - 1 - np.floor((y - oy) / res).astype(int), np.floor((x - ox) / res).astype(int)
def occ(x, y):
    r, c = cell(x, y)
    inside = (c >= 0) & (c < W) & (r >= 0) & (r < H)
    out = np.ones_like(x, dtype=bool)
    out[inside] = ~free[r[inside], c[inside]]
    return out

cl = np.loadtxt(f'{a.track}/centerline.csv', delimiter=',', comments='#')[:, :2]
if a.reverse: cl = cl[::-1]
seg = np.diff(np.vstack([cl, cl[:1]]), axis=0); s_cum = np.concatenate([[0], np.cumsum(np.linalg.norm(seg, axis=1))])
L = s_cum[-1]
assert not occ(cl[:, 0], cl[:, 1]).any(), 'centerline not in map frame'
if a.obstacle >= 0:   # 0.3 m box on the centerline (offset sideways by obs_off)
    k = a.obstacle; d = cl[(k+1) % len(cl)] - cl[k]; nrm = np.array([-d[1], d[0]]) / np.linalg.norm(d)
    bx, by = cl[k] + a.obs_off * nrm
    c0, r0 = int((bx - ox) / res), H - 1 - int((by - oy) / res)
    free[r0-3:r0+3, c0-3:c0+3] = False
    obs_rows, obs_cols = (r0 - 3, r0 + 3), (c0 - 3, c0 + 3)

N, AMIN, AINC, RMAX = 1081, -2.35619, 0.004363323, 10.0
beam = AMIN + np.arange(N) * AINC
SELF_DEG, SELF_R = (107.0, 111.25), 0.07   # --junk self: where and how far the car's Wi-Fi antennas read
NO_ECHO = 65.533                            # the Hokuyo's no-echo code, as the car's driver publishes it
i_self = np.round((np.radians(SELF_DEG) - AMIN) / AINC).astype(int)   # first and last beam, inclusive
steps = np.arange(0.02, RMAX, 0.02)
def scan(x, y, th, rng):
    ang = th + beam
    px = x + np.outer(np.cos(ang), steps); py = y + np.outer(np.sin(ang), steps)
    hit = occ(px.ravel(), py.ravel()).reshape(px.shape)
    first = np.where(hit.any(1), hit.argmax(1), -1)
    r = np.where(first >= 0, steps[np.maximum(first, 0)], np.inf)
    if a.noise: r = r + rng.normal(0, a.noise, N)
    if 'dark' in a.junk:   # beams that end on the obstacle get no echo: a dark or glossy box
        hr, hc = cell(px[np.arange(N), np.maximum(first, 0)], py[np.arange(N), np.maximum(first, 0)])
        on_box = (hr >= obs_rows[0]) & (hr < obs_rows[1]) & (hc >= obs_cols[0]) & (hc < obs_cols[1])
        r[(first >= 0) & on_box] = NO_ECHO
    r[r > a.echo_max] = NO_ECHO                                      # nothing echoes from beyond echo_max
    if 'body' in a.junk: r[:12] = 0.04; r[-12:] = 0.04            # car's own chassis at the scan edges (< range_min)
    if 'err' in a.junk: r[rng.integers(0, N, 3)] = 0.01            # Hokuyo error-code beams (< range_min)
    if 'self' in a.junk: r[i_self[0]:i_self[1] + 1] = SELF_R        # the car's Wi-Fi antennas (> range_min)
    if 'inf' in a.junk: r[np.isinf(r) | (r > 9.9)] = np.inf
    return r

WB, LOCK = 0.33, 0.524
LIDAR_FWD = 0.27   # lidar ahead of rear axle
def crashed(x, y, th):   # car body 0.50 x 0.27 m around rear axle (-0.1 .. 0.4)
    xs = np.linspace(-0.10, 0.40, 8); ys = np.linspace(-0.135, 0.135, 4)
    gx, gy = np.meshgrid(xs, ys); gx, gy = gx.ravel(), gy.ravel()
    c, s = np.cos(th), np.sin(th)
    return occ(x + c * gx - s * gy, y + s * gx + c * gy).any()

if a.node == 'ftg':
    from control.follow_the_gap_node import ReactiveFollowGap as Cls
    node = Cls(parameter_overrides=[Parameter('speed', a.speed), Parameter('require_deadman', False)]   # no joystick here
               + [Parameter(k, yaml.safe_load(v)) for k, v in (p.split('=', 1) for p in a.param)])   # typed as ROS
else:
    from control.disparity_gap_node import DisparityGapFollow as Cls
    node = Cls(parameter_overrides=[Parameter('max_speed', a.speed)])
pub = node.drive_pub if a.node == 'ftg' else node.pub

i0 = a.start % len(cl)
x, y = cl[i0]; nxt = cl[(i0 + 1) % len(cl)]; th = np.arctan2(nxt[1] - y, nxt[0] - x)
x -= 0.15 * np.cos(th); y -= 0.15 * np.sin(th)   # rear axle behind centerline point
dt, t = 0.025, 0.0
rng = np.random.default_rng(0)
def proj(x, y):
    d = np.hypot(cl[:, 0] - x, cl[:, 1] - y); k = d.argmin(); return s_cum[k], d[k]
s_prev, _ = proj(x, y); progress = 0.0; laps_t = []; steer = 0.0; min_wall = np.inf; trace = []
lateral = []; cmds = []   # the commands as published: speed, steering
while t < a.time:
    lx, ly = x + LIDAR_FWD * np.cos(th), y + LIDAR_FWD * np.sin(th)
    sc = LaserScan(); sc.angle_min, sc.angle_max, sc.angle_increment = AMIN, -AMIN, AINC
    sc.range_min, sc.range_max = a.range_min, RMAX
    r = scan(lx, ly, th, rng); min_wall = min(min_wall, float(np.min(r)))
    sc.ranges = list(r)
    n0 = len(pub.msgs); node.lidar_callback(sc)
    cmd = pub.msgs[-1].drive if len(pub.msgs) > n0 else None
    v = cmd.speed if cmd else 0.0; target = np.clip(cmd.steering_angle if cmd else 0.0, -LOCK, LOCK)
    steer = target if a.steer_lag == 0 else steer + (target - steer) * min(1, dt / a.steer_lag)
    x += v * np.cos(th) * dt; y += v * np.sin(th) * dt; th += v / WB * np.tan(steer) * dt
    t += dt
    s, dlat = proj(x, y); ds = s - s_prev
    if ds < -L / 2: ds += L
    if ds > L / 2: ds -= L
    progress += ds; s_prev = s; lateral.append(dlat)
    if progress >= L * (len(laps_t) + 1): laps_t.append(t)
    trace.append((t, x, y, th, v, steer)); cmds.append((v, target))
    if crashed(x, y, th):
        print(f'CRASH t={t:.1f}s progress={progress:.1f}m ({progress / L:.2f} laps) at ({x:.2f},{y:.2f}) v={v:.2f}')
        break
    if v == 0 and t > 2 and all(tr[4] == 0 for tr in trace[-40:]):
        print(f'STOPPED t={t:.1f}s progress={progress:.1f}m'); break
else:
    pass
lt = np.diff([0] + laps_t)
cv, cs = np.array(cmds).T
flips = int(np.sum((cv[1:] > 0) != (cv[:-1] > 0)))   # stop <-> go switches of the speed command: the flicker
dsteer = float(np.max(np.abs(np.diff(cs)))) if len(cs) > 1 else 0.0   # largest steering change in one scan
print(f'node={a.node} speed={a.speed} rev={a.reverse} noise={a.noise} lag={a.steer_lag} start={i0} '
      f'junk={a.junk or "-"} range_min={a.range_min} echo_max={a.echo_max} obstacle={a.obstacle} '
      f'param={a.param or "-"}: '
      f'laps={len(laps_t)} lap_times={np.round(lt, 1).tolist()} progress={progress / L:.2f} '
      f'mean|lat|={np.mean(lateral):.2f}m max|lat|={np.max(lateral):.2f}m min_lidar={min_wall:.2f}m track={L:.1f}m '
      f'stop/go={flips} max|dsteer|={dsteer:.2f}rad')
if a.trace: np.save(a.trace, np.array(trace))
