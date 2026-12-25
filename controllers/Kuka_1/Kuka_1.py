import math
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from controller import Robot


MATRIX_POSITIONS = [
    (-2.01, 0.39), (-2.01, 0.63), (-2.01, 0.87), (-2.01, 1.11),
    (-2.23, 0.39), (-2.23, 0.63), (-2.23, 0.87), (-2.23, 1.11),
]
CUBE_POSITIONS = {
    'yellow': (-1.75, -0.30),
    'blue':   (-1.75, -0.60),
    'red':    (-1.75, -0.90),
    'green':  (-1.75, -1.20),
}

PLATFORM_DROP_POS = (-1.00, 0.0)
PLATFORM_DROP_ANGLE = 0.0
PASSAGE_SIDE1 = (-1.00, 1.325)
PASSAGE_SIDE2 = (1.00, 1.325)

PLATFORM_PICK_POS = (1.00, 0.0)
PLATFORM_PICK_ANGLE = math.pi

DEST_POSITIONS = {
    'yellow': (1.75,  1.20),
    'red':    (1.75,  0.40),
    'green':  (1.75, -0.40),
    'blue':   (1.75, -1.20),
}
CUBE_APPROACH_ANGLE = math.pi
DEST_APPROACH_ANGLE = 0.0
CARRY_POSE = [0.0, -0.35, -0.95, -0.80, 0.0]

CUBES_PER_TRIP = 2
PLATFORM_LANES = [0.10, -0.10]
PLATE_HIGH_POSE = [0.0, 0.678, 0.682, 1.74, 0.0]
PLATE_LOW_POSE = [0.0, 0.92, 0.42, 1.78, 0.0]
PLATE_TILT_HIGH_POSE = [0.0, 0.117, 1.424, 1.077, 0.0]
PLATE_TILT_LOW_POSE = [0.0, 0.16, 1.728, 0.73, 0.0]
SIDE2_PICK_POSE = [0.0, -0.383, -0.931, -0.78, 0.0]


class Kuka1Controller(Node):
    def __init__(self):
        super().__init__('kuka_1')
        self.robot = Robot()
        self.timestep = int(self.robot.getBasicTimeStep())

        self.pub_to_kuka2 = self.create_publisher(String, '/kuka1_to_kuka2', 10)
        self.sub_from_kuka2 = self.create_subscription(
            String, '/kuka2_to_kuka1', self.on_kuka2_reply, 10
        )
        self.kuka2_ready = False

        self.gps = self.robot.getDevice('gps')
        self.gps.enable(self.timestep)

        self.compass = self.robot.getDevice('compass')
        self.compass.enable(self.timestep)

        self.camera = self.robot.getDevice('camera')
        self.camera.enable(self.timestep)

        self.wheels = [self.robot.getDevice(f'wheel{i}') for i in range(1, 5)]
        for w in self.wheels:
            w.setPosition(float('inf'))
            w.setVelocity(0.0)

        self.arm = [self.robot.getDevice(f'arm{i}') for i in range(1, 6)]
        self.finger_left = self.robot.getDevice('finger::left')
        self.finger_right = self.robot.getDevice('finger::right')

        self.get_logger().info('[kuka_1] ready')

    def detect_color(self):
        img = self.camera.getImage()
        w = self.camera.getWidth()
        h = self.camera.getHeight()
        counts = {'yellow': 0, 'red': 0, 'green': 0, 'blue': 0}

        for x in range(0, w, 4):
            for y in range(0, h, 4):
                r = self.camera.imageGetRed(img, w, x, y)
                g = self.camera.imageGetGreen(img, w, x, y)
                b = self.camera.imageGetBlue(img, w, x, y)

                if r > 60 and g > 60 and abs(r - g) < 50 and b < min(r, g) - 25:
                    counts['yellow'] += 1
                elif r > g + 30 and r > b + 30:
                    counts['red'] += 1
                elif g > r + 30 and g > b + 30:
                    counts['green'] += 1
                elif b > r + 30 and b > g + 30:
                    counts['blue'] += 1

        best_color = max(counts, key=counts.get)
        self.get_logger().info(f'[kuka_1] pixel votes: {counts}')
        return best_color if counts[best_color] > 5 else 'unknown'

    def on_kuka2_reply(self, msg):
        self.get_logger().info(f'[kuka_1] received from kuka_2: "{msg.data}"')
        if msg.data.startswith('READY_ON_SIDE2:'):
            self.kuka2_ready = True

    def step_sim(self, steps=1):
        for _ in range(steps):
            if self.robot.step(self.timestep) == -1 or not rclpy.ok():
                return False
            rclpy.spin_once(self, timeout_sec=0.0)
        return True

    def set_arm_pose(self, positions, wait_steps=40):
        for motor, pos in zip(self.arm, positions):
            motor.setPosition(pos)
        self.step_sim(wait_steps)

    def open_gripper(self):
        self.finger_left.setPosition(0.025)
        self.finger_right.setPosition(0.025)
        self.step_sim(20)

    def close_gripper(self):
        self.finger_left.setPosition(0.0)
        self.finger_right.setPosition(0.0)
        self.step_sim(30)

    def pick_cube(self):
        pos = self.gps.getValues()
        self.get_logger().info(
            f'[kuka_1] picking at GPS=({pos[0]:.3f}, {pos[1]:.3f}), heading={self.get_heading():.2f}'
        )
        for motor in self.arm:
            motor.setVelocity(0.6)

        self.open_gripper()
        self.step_sim(15)
        self.set_arm_pose([0.0, -0.65, -1.55, -0.93, 0.0], wait_steps=60)
        self.set_arm_pose([0.0, -0.97, -1.55, -0.61, 0.0], wait_steps=70)
        self.close_gripper()
        self.set_arm_pose([0.0, -0.65, -1.55, -0.93, 0.0], wait_steps=60)
        self.set_arm_pose(CARRY_POSE, wait_steps=70)

        for motor in self.arm:
            motor.setVelocity(1.5)

    def place_on_platform(self):
        for motor in self.arm:
            motor.setVelocity(1.0)
        self.set_arm_pose([0.0, -0.45, -1.05, -0.80, 0.0], wait_steps=60)
        self.open_gripper()
        self.step_sim(15)
        self.set_arm_pose([0.0, 0.0, 0.0, 0.0, 0.0], wait_steps=70)
        for motor in self.arm:
            motor.setVelocity(1.5)

    def pick_from_platform_side2(self):
        for motor in self.arm:
            motor.setVelocity(1.0)
        self.open_gripper()
        self.step_sim(15)
        self.set_arm_pose([0.0, -0.35, -0.95, -0.80, 0.0], wait_steps=60)
        self.set_arm_pose(SIDE2_PICK_POSE, wait_steps=60)
        self.close_gripper()
        self.set_arm_pose(CARRY_POSE, wait_steps=60)
        for motor in self.arm:
            motor.setVelocity(1.5)

    def place_on_ground(self):
        for motor in self.arm:
            motor.setVelocity(1.0)
        self.set_arm_pose([0.0, -0.65, -1.55, -0.93, 0.0], wait_steps=60)
        self.set_arm_pose([0.0, -0.97, -1.55, -0.61, 0.0], wait_steps=60)
        self.open_gripper()
        self.step_sim(15)
        self.set_arm_pose([0.0, 0.0, 0.0, 0.0, 0.0], wait_steps=70)
        for motor in self.arm:
            motor.setVelocity(1.5)

    def load_on_plate(self, high_pose=PLATE_HIGH_POSE, low_pose=PLATE_LOW_POSE):
        for motor in self.arm:
            motor.setVelocity(1.0)
        self.set_arm_pose([0.0, 0.0, 0.0, 0.0, 0.0], wait_steps=60)
        self.set_arm_pose(high_pose, wait_steps=70)
        self.set_arm_pose(low_pose, wait_steps=40)
        self.open_gripper()
        self.step_sim(15)
        self.set_arm_pose(high_pose, wait_steps=40)
        self.set_arm_pose([0.0, 0.0, 0.0, 0.0, 0.0], wait_steps=70)
        for motor in self.arm:
            motor.setVelocity(1.5)

    def take_from_plate(self):
        for motor in self.arm:
            motor.setVelocity(1.0)
        self.open_gripper()
        self.set_arm_pose(PLATE_HIGH_POSE, wait_steps=70)
        self.set_arm_pose(PLATE_LOW_POSE, wait_steps=40)
        self.close_gripper()
        self.set_arm_pose(PLATE_HIGH_POSE, wait_steps=40)
        self.set_arm_pose([0.0, 0.0, 0.0, 0.0, 0.0], wait_steps=70)
        self.set_arm_pose(CARRY_POSE, wait_steps=60)
        for motor in self.arm:
            motor.setVelocity(1.5)

    def set_wheels_velocity(self, vx, vy, omega):
        self.wheels[0].setVelocity(vx - vy + omega)
        self.wheels[1].setVelocity(vx + vy - omega)
        self.wheels[2].setVelocity(vx + vy + omega)
        self.wheels[3].setVelocity(vx - vy - omega)

    def get_heading(self):
        north = self.compass.getValues()
        return math.atan2(north[0], north[1])

    def turn_to(self, target_angle, tolerance=0.02):
        while self.step_sim(1):
            angle_diff = math.atan2(
                math.sin(target_angle - self.get_heading()),
                math.cos(target_angle - self.get_heading()),
            )
            if abs(angle_diff) < tolerance:
                self.set_wheels_velocity(0.0, 0.0, 0.0)
                break
            omega = max(-2.0, min(2.0, angle_diff * 3.0))
            self.set_wheels_velocity(0.0, 0.0, omega)

    def move_to(self, target_x, target_y, tolerance=0.05):
        while self.step_sim(1):
            pos = self.gps.getValues()
            dx = target_x - pos[0]
            dy = target_y - pos[1]
            distance = math.hypot(dx, dy)

            if distance < tolerance:
                self.set_wheels_velocity(0.0, 0.0, 0.0)
                break

            target_angle = math.atan2(dy, dx)
            angle_diff = math.atan2(
                math.sin(target_angle - self.get_heading()),
                math.cos(target_angle - self.get_heading()),
            )

            omega = max(-2.5, min(2.5, angle_diff * 3.0))

            if distance < 0.08 and abs(angle_diff) > math.pi / 2:
                self.set_wheels_velocity(-max(0.2, distance * 4.0), 0.0, 0.0)
            elif abs(angle_diff) > 0.15:
                self.set_wheels_velocity(0.0, 0.0, omega)
            else:
                speed = min(6.0, max(0.2, distance * 6.0))
                self.set_wheels_velocity(speed, 0.0, omega)

    def dock_at(self, target_x, target_y, target_angle, tolerance=0.004):
        self.move_to(target_x, target_y, tolerance=0.012)
        self.turn_to(target_angle, tolerance=0.02)
        while self.step_sim(1):
            pos = self.gps.getValues()
            heading = self.get_heading()
            dx = target_x - pos[0]
            dy = target_y - pos[1]
            angle_diff = math.atan2(
                math.sin(target_angle - heading),
                math.cos(target_angle - heading),
            )
            if math.hypot(dx, dy) < tolerance and abs(angle_diff) < 0.01:
                self.set_wheels_velocity(0.0, 0.0, 0.0)
                break
            forward = dx * math.cos(heading) + dy * math.sin(heading)
            right = dx * math.sin(heading) - dy * math.cos(heading)
            self.set_wheels_velocity(
                max(-1.0, min(1.0, forward * 15.0)),
                max(-1.0, min(1.0, right * 15.0)),
                max(-1.0, min(1.0, angle_diff * 6.0)),
            )

    def read_color_matrix(self):
        colors = []
        for idx, (mx, my) in enumerate(MATRIX_POSITIONS, start=1):
            self.move_to(mx, my)
            self.step_sim(5)
            color = self.detect_color()
            colors.append(color)
            self.get_logger().info(f'[kuka_1] color #{idx}: {color}')
        return colors[:4], colors[4:]

    def run(self):
        self.step_sim(10)

        cube_order, dest_order = self.read_color_matrix()
        self.get_logger().info(f'[kuka_1] cubes order: {cube_order}')
        self.get_logger().info(f'[kuka_1] cube destination: {dest_order}')

        tasks = []
        for cube_color, dest_color in zip(cube_order, dest_order):
            if cube_color not in CUBE_POSITIONS or dest_color not in DEST_POSITIONS:
                self.get_logger().error(f'unknown color: {cube_color} -> {dest_color}')
                continue
            tasks.append((cube_color, dest_color))

        for i in range(0, len(tasks), CUBES_PER_TRIP):
            trip = tasks[i:i + CUBES_PER_TRIP]
            colors = ','.join(cube_color for cube_color, _ in trip)
            last = len(trip) - 1

            for n, (cube_color, _) in enumerate(trip):
                self.get_logger().info(f'[kuka_1] picking cube ({cube_color})')
                self.dock_at(*CUBE_POSITIONS[cube_color], CUBE_APPROACH_ANGLE)
                self.pick_cube()
                if n < last:
                    self.load_on_plate()

            self.get_logger().info(f'[kuka_1] placing ({colors}) on platform')
            self.move_to(-1.35, 0.0, tolerance=0.05)
            for n in range(last, -1, -1):
                self.dock_at(PLATFORM_DROP_POS[0], PLATFORM_LANES[n], PLATFORM_DROP_ANGLE)
                if n < last:
                    self.take_from_plate()
                self.place_on_platform()

            self.kuka2_ready = False
            msg = String()
            msg.data = f'CUBES_READY:{colors}'
            self.pub_to_kuka2.publish(msg)

            self.move_to(*PASSAGE_SIDE1)
            self.move_to(*PASSAGE_SIDE2)
            self.move_to(*PLATFORM_PICK_POS, tolerance=0.012)
            self.turn_to(PLATFORM_PICK_ANGLE, tolerance=0.01)

            while not self.kuka2_ready:
                if not self.step_sim(1):
                    return

            self.get_logger().info(f'[kuka_1] receiving ({colors}) from Side 2')
            for n in range(last, -1, -1):
                self.dock_at(PLATFORM_PICK_POS[0], PLATFORM_LANES[n], PLATFORM_PICK_ANGLE)
                self.pick_from_platform_side2()
                if n > 0:
                    self.load_on_plate(PLATE_TILT_HIGH_POSE, PLATE_TILT_LOW_POSE)

            for n, (cube_color, dest_color) in enumerate(trip):
                self.get_logger().info(f'[kuka_1] placing cube ({cube_color}) on ({dest_color}) zone')
                self.move_to(*DEST_POSITIONS[dest_color], tolerance=0.02)
                self.turn_to(DEST_APPROACH_ANGLE, tolerance=0.02)
                if n > 0:
                    self.take_from_plate()
                self.place_on_ground()

            self.move_to(*PASSAGE_SIDE2)
            self.move_to(*PASSAGE_SIDE1)

        self.get_logger().info('[kuka_1] all cubes arrived!')
        while self.step_sim(1):
            pass


def main():
    rclpy.init()
    node = Kuka1Controller()
    try:
        node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()