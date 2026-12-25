import math
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from controller import Robot


PLATFORM_SIDE1_POS = (-0.03, 0.0)
PLATFORM_SIDE2_POS = (0.055, 0.0)
CARRY_POSE = [0.0, -0.35, -0.95, -0.80, 0.0]

PLATFORM_LANES = [0.10, -0.10]
PLATE_HIGH_POSE = [0.0, 0.678, 0.682, 1.74, 0.0]
PLATE_LOW_POSE = [0.0, 0.92, 0.42, 1.78, 0.0]


class Kuka2Controller(Node):
    def __init__(self):
        super().__init__('kuka_2')
        self.robot = Robot()
        self.timestep = int(self.robot.getBasicTimeStep())

        self.sub_from_kuka1 = self.create_subscription(
            String, '/kuka1_to_kuka2', self.on_kuka1_msg, 10
        )
        self.pub_to_kuka1 = self.create_publisher(String, '/kuka2_to_kuka1', 10)
        self.pending_cubes = None

        self.gps = self.robot.getDevice('gps')
        self.gps.enable(self.timestep)
        self.compass = self.robot.getDevice('compass')
        self.compass.enable(self.timestep)

        self.wheels = [self.robot.getDevice(f'wheel{i}') for i in range(1, 5)]
        for w in self.wheels:
            w.setPosition(float('inf'))
            w.setVelocity(0.0)

        self.arm = [self.robot.getDevice(f'arm{i}') for i in range(1, 6)]
        self.finger_left = self.robot.getDevice('finger::left')
        self.finger_right = self.robot.getDevice('finger::right')

        self.get_logger().info('[kuka_2] ready to receive cubes')

    def on_kuka1_msg(self, msg):
        if msg.data.startswith('CUBES_READY:'):
            self.pending_cubes = msg.data.split(':')[1]
            self.get_logger().info(f'[kuka_2] signal arrived : {self.pending_cubes}')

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

    def load_on_plate(self):
        for motor in self.arm:
            motor.setVelocity(1.0)
        self.set_arm_pose([0.0, 0.0, 0.0, 0.0, 0.0], wait_steps=60)
        self.set_arm_pose(PLATE_HIGH_POSE, wait_steps=70)
        self.set_arm_pose(PLATE_LOW_POSE, wait_steps=40)
        self.open_gripper()
        self.step_sim(15)
        self.set_arm_pose(PLATE_HIGH_POSE, wait_steps=40)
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

            if abs(angle_diff) > 0.15:
                self.set_wheels_velocity(0.0, 0.0, omega)
            else:
                speed = min(6.0, max(0.25, distance * 6.0))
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

    def pick_from_platform(self):
        pos = self.gps.getValues()
        self.get_logger().info(
            f'[kuka_2] picking at GPS=({pos[0]:.3f}, {pos[1]:.3f}), heading={self.get_heading():.2f}'
        )
        for motor in self.arm:
            motor.setVelocity(1.0)

        self.open_gripper()
        self.step_sim(15)
        self.set_arm_pose([0.0, -0.65, -1.55, -0.93, 0.0], wait_steps=75)
        self.set_arm_pose([0.0, -0.97, -1.55, -0.61, 0.0], wait_steps=60)
        self.close_gripper()
        self.set_arm_pose([0.0, -0.65, -1.55, -0.93, 0.0], wait_steps=60)
        self.set_arm_pose(CARRY_POSE, wait_steps=60)

        for motor in self.arm:
            motor.setVelocity(1.5)

    def place_on_platform_side2(self):
        for motor in self.arm:
            motor.setVelocity(1.0)

        self.set_arm_pose([0.0, -0.65, -1.55, -0.93, 0.0], wait_steps=75)
        self.set_arm_pose([0.0, -0.97, -1.55, -0.61, 0.0], wait_steps=60)
        self.open_gripper()
        self.step_sim(15)
        self.set_arm_pose([0.0, 0.0, 0.0, 0.0, 0.0], wait_steps=75)

        for motor in self.arm:
            motor.setVelocity(1.5)

    def run(self):
        while self.step_sim(1):
            if self.pending_cubes is not None:
                colors = self.pending_cubes
                self.pending_cubes = None
                count = len(colors.split(','))

                for n in range(count - 1, -1, -1):
                    self.dock_at(PLATFORM_SIDE1_POS[0], PLATFORM_LANES[n], math.pi)
                    self.pick_from_platform()
                    if n > 0:
                        self.load_on_plate()

                for n in range(count):
                    self.dock_at(PLATFORM_SIDE2_POS[0], PLATFORM_LANES[n], 0.0)
                    if n > 0:
                        self.take_from_plate()
                    self.place_on_platform_side2()

                reply = String()
                reply.data = f'READY_ON_SIDE2:{colors}'
                self.pub_to_kuka1.publish(reply)
                self.get_logger().info(f'[kuka_2] cubes ({colors}) are on the other side')


def main():
    rclpy.init()
    node = Kuka2Controller()
    try:
        node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()