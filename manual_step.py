import time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist

STEP_TIME = 0.3
STEP_TIME_SHORT = STEP_TIME / 8
STEP_SPEED = 0.12
MAX_ANG = 0.8

COMMANDS = {
    'move_forward':  (STEP_SPEED, 0.0, 0.0, STEP_TIME_SHORT),
    'move_backward': (-STEP_SPEED, 0.0, 0.0, STEP_TIME_SHORT),
    'turn_left':     (0.0, 0.0, MAX_ANG, STEP_TIME_SHORT),
    'turn_right':    (0.0, 0.0, -MAX_ANG, STEP_TIME_SHORT),
    'strafe_left':   (0.0, STEP_SPEED, 0.0, STEP_TIME),
    'strafe_right':  (0.0, -STEP_SPEED, 0.0, STEP_TIME),
}

ALIASES = {
    'f': 'move_forward', 'forward': 'move_forward',
    'b': 'move_backward', 'backward': 'move_backward',
    'l': 'turn_left', 'left': 'turn_left',
    'r': 'turn_right', 'right': 'turn_right',
    'sl': 'strafe_left',
    'sr': 'strafe_right',
}


class ManualStep(Node):

    def __init__(self):
        super().__init__('manual_step')
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)

    def step(self, lx, ly, az, duration):
        t = Twist()
        t.linear.x = lx
        t.linear.y = ly
        t.angular.z = az
        end = time.time() + duration
        while time.time() < end:
            self.pub.publish(t)
            time.sleep(0.05)
        self.pub.publish(Twist())


def main():
    rclpy.init()
    n = ManualStep()

    print('Commands: move_forward, move_backward, turn_left, turn_right, strafe_left, strafe_right, quit')
    print('(short forms also work: f, b, l, r, sl, sr)')

    try:
        while True:
            cmd = input('> ').strip().lower()

            if cmd in ('quit', 'q', 'exit'):
                break

            cmd = ALIASES.get(cmd, cmd)

            if cmd not in COMMANDS:
                print('unknown command')
                continue

            lx, ly, az, duration = COMMANDS[cmd]
            n.step(lx, ly, az, duration)
            print('  -> did: %s' % cmd)

    except KeyboardInterrupt:
        pass

    n.pub.publish(Twist())
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
