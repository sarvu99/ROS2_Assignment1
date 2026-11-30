"""Offline comparison of odometry integrators on a 2 m square at 0.5 m/s.

No ROS needed:  python3 square_test.py
The command is a function of time (like a real /cmd_vel stream); the integrator
samples it only at its own ticks (zero-order hold), exactly like odom_node does
with "the latest message".
"""
import math

V = 0.5            # m/s
SIDE = 2.0         # m
W = 0.5            # rad/s while turning
T_SIDE = SIDE / V                  # 4 s
T_TURN = (math.pi / 2) / W         # 3.14159 s  (not a whole number of seconds!)


def command(t):
    """(v, w) at time t. 4 x [straight, turn on the spot]."""
    period = T_SIDE + T_TURN
    k = t % period
    return (V, 0.0) if k < T_SIDE else (0.0, W)


def run(hz, arc, turn_v=0.0):
    dt = 1.0 / hz
    total = 4 * (T_SIDE + T_TURN)
    x = y = th = 0.0
    n = int(round(total / dt))
    for i in range(n):
        v, w = command(i * dt)           # command sampled at the START of the tick
        if turn_v and w:
            v = turn_v
        if arc and abs(w) > 1e-9:
            x += (v / w) * (math.sin(th + w * dt) - math.sin(th))
            y += (v / w) * (math.cos(th) - math.cos(th + w * dt))
        else:
            x += v * math.cos(th) * dt
            y += v * math.sin(th) * dt
        th += w * dt
    return x, y, th


def main():
    for label, hz, arc in [('simple 20 Hz', 20, False),
                           ('simple  1 Hz', 1, False),
                           ('arc    20 Hz', 20, True)]:
        x, y, th = run(hz, arc)
        print(f'{label}: x={x:7.3f} y={y:7.3f} th={math.degrees(th) % 360:7.2f} deg  '
              f'distance from start={math.hypot(x, y):.3f} m')
    print('--- same, but corners driven while moving (v=0.5 during turns) ---')
    for label, hz, arc in [('simple 20 Hz', 20, False),
                           ('simple  1 Hz', 1, False),
                           ('arc    20 Hz', 20, True)]:
        x, y, th = run(hz, arc, turn_v=0.5)
        print(f'{label}: x={x:7.3f} y={y:7.3f} th={math.degrees(th) % 360:7.2f} deg  '
              f'distance from start={math.hypot(x, y):.3f} m')


if __name__ == '__main__':
    main()
