import math
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu, JointState
from geometry_msgs.msg import Twist
from rm_msgs.msg import WheelLegCmd

from wheel_leg_controller.vmc import FiveLinksParam
from wheel_leg_controller.lqr import LqrController
from wheel_leg_controller.climb import VelocityRampFilter


class PIDController:
    """腿长闭环 PID（移植自主循环 PIDController）。"""

    def __init__(self, kp, ki, kd, max_out, max_i, feedforward=0.0):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.max_out = max_out
        self.max_i = max_i
        self.feedforward = feedforward
        self.integral = 0.0
        self.prev_error = 0.0

    def compute(self, current, target):
        error = target - current
        self.integral += error
        self.integral = float(np.clip(self.integral, -self.max_i, self.max_i))
        derivative = error - self.prev_error
        self.prev_error = error
        output = self.kp * error + self.ki * self.integral + self.kd * derivative + self.feedforward
        return float(np.clip(output, -self.max_out, self.max_out))


class WheelLegController(Node):
    def __init__(self):
        super().__init__('wheel_leg_controller')

        # ---- 周期与常量（与仿真 dt=0.002 一致）----
        self.dt = 0.002
        self.wheel_radius = 0.06
        self.target_length = 0.10  # 目标腿长 m
        self.wheel_torque_limit = 1.5  # LQR 轮力矩限幅

        # ---- 速度指令：target_v 原始目标，current_v 经爬坡滤波后喂给 LQR ----
        self.target_v = 0.0
        self.current_v = 0.0
        self.ramp = VelocityRampFilter(dt=self.dt, accel_rate=0.8, decel_rate=1.4)

        # ---- 机体姿态（IMU 四元数 -> pitch）----
        self.pitch = 0.0
        self.gyro_pitch = 0.0

        # ---- 关节缓存（position/velocity, rad, rad/s）----
        # JOINT_NAMES: right1,right2,left1,left2,rightwheel,leftwheel
        self.right1 = 0.0
        self.right2 = 0.0
        self.left1 = 0.0
        self.left2 = 0.0
        self.rightwheel_pos = 0.0
        self.leftwheel_pos = 0.0
        self.rightwheel_vel = 0.0
        self.leftwheel_vel = 0.0

        # ---- 五连杆运动学对象（左右各一）----
        self.links_left = FiveLinksParam(self.dt)
        self.links_right = FiveLinksParam(self.dt)

        # ---- LQR 对象（左右各一）----
        self.lqr_left = LqrController(self.dt)
        self.lqr_right = LqrController(self.dt)

        # ---- 腿长 PID（增益照主循环 157/158 行）----
        self.left_L0_pid = PIDController(700.0, 0.0, 5.0, 150.0, 0.0)
        self.right_L0_pid = PIDController(700.0, 0.0, 5.0, 150.0, 0.0)

        self.create_subscription(Imu, '/imu', self.imu_cb, 10)
        self.create_subscription(JointState, '/joint_states', self.joint_cb, 10)
        self.create_subscription(Twist, '/cmd_vel', self.cmd_vel_cb, 10)
        self.cmd_pub = self.create_publisher(WheelLegCmd, '/actuator_cmd', 10)
        self.timer = self.create_timer(self.dt, self.tick)

    # ---------- 回调：只缓存最新值 ----------
    def imu_cb(self, msg):
        x, y, z, w = msg.orientation.x, msg.orientation.y, msg.orientation.z, msg.orientation.w
        sin_pitch = 2.0 * (w * y - z * x)
        sin_pitch = max(-1.0, min(1.0, sin_pitch))
        pitch_raw = math.asin(sin_pitch)
        gyro_raw = msg.angular_velocity.y
        # 对齐主循环口径：pitch、gyro_pitch 取负后再喂 LQR
        self.pitch = -pitch_raw
        self.gyro_pitch = -gyro_raw

    def cmd_vel_cb(self, msg):
        self.target_v = msg.linear.x

    def joint_cb(self, msg):
        if len(msg.position) >= 6:
            self.right1 = msg.position[0]
            self.right2 = msg.position[1]
            self.left1 = msg.position[2]
            self.left2 = msg.position[3]
            self.rightwheel_pos = msg.position[4]
            self.leftwheel_pos = msg.position[5]
        if len(msg.velocity) >= 6:
            self.rightwheel_vel = msg.velocity[4]
            self.leftwheel_vel = msg.velocity[5]

    # ---------- 单条腿：正运动学 + 腿长闭环 + LQR 状态/K 矩阵 ----------
    def leg_step(self, links, lqr, leg_flag, m1, m2, motor_pos, motor_speed, l0_pid):
        links.forward_kinematics_cal(leg_flag, m1, m2, self.pitch, self.gyro_pitch)
        lqr.states_update(leg_flag, links, self.pitch, self.gyro_pitch,
                          motor_pos, motor_speed, self.wheel_radius)
        lqr.calc_k_matrix_from_poly(links.L_0)

        # 腿长闭环 -> F_0
        f0_ctrl = l0_pid.compute(links.L_0, self.target_length)
        cos_theta = math.cos(links.theta)
        support = (4.0 / cos_theta) if abs(cos_theta) > 1e-3 else 0.0
        f0 = support + f0_ctrl
        f0 = float(np.clip(f0, -100.0, 100.0))

        # LQR 力矩：T_p 腿摆力矩，wheel_T 轮力矩（yaw 环阶段5 暂不接）
        t_p = lqr.leg_torque_p()
        wheel_t = lqr.wheel_torque()

        t1, t2 = links.vmc_torque_cal(f0, t_p)
        return t1, t2, wheel_t, links.L_0

    def tick(self):
        # 速度爬坡滤波：target_v -> current_v，再喂 LQR 的 v_set
        self.current_v = self.ramp.update(self.current_v, self.target_v)

        # 共模里程计（左右轮取平均，照主循环）
        common_pos = (self.leftwheel_pos - self.rightwheel_pos) / 2.0
        common_speed = (self.leftwheel_vel - self.rightwheel_vel) / 2.0

        # x_b_set 站桩冻结：只有在运动时才跟随当前位移，站桩保持不变
        if not (self.current_v == 0.0 and self.target_v == 0.0):
            self.lqr_left.x_b_set = common_pos * self.wheel_radius
            self.lqr_right.x_b_set = common_pos * self.wheel_radius
        self.lqr_left.v_set = self.current_v
        self.lqr_right.v_set = self.current_v

        # 左腿 flag=1：传 +common_pos/+common_speed；右腿 flag=0：传 -common_*
        l_t1, l_t2, left_wheel_T, _ = self.leg_step(
            self.links_left, self.lqr_left, 1,
            self.left1, self.left2, common_pos, common_speed, self.left_L0_pid)
        r_t1, r_t2, right_wheel_T, _ = self.leg_step(
            self.links_right, self.lqr_right, 0,
            self.right1, self.right2, -common_pos, -common_speed, self.right_L0_pid)

        # 轮力矩符号（照主循环）：左轮 -wheel_T，右轮 +wheel_T；阶段5 无 yaw 环
        left_wheel_T = -left_wheel_T
        right_wheel_T = right_wheel_T
        left_wheel_T = float(np.clip(left_wheel_T, -self.wheel_torque_limit, self.wheel_torque_limit))
        right_wheel_T = float(np.clip(right_wheel_T, -self.wheel_torque_limit, self.wheel_torque_limit))

        cmd = WheelLegCmd()
        # 腿关节力矩：左腿返回取负，右腿返回取正（电机安装反向）
        cmd.left_phi1 = float(np.clip(-l_t1, -6.0, 6.0))
        cmd.left_phi4 = float(np.clip(-l_t2, -6.0, 6.0))
        cmd.right_phi1 = float(np.clip(r_t1, -6.0, 6.0))
        cmd.right_phi4 = float(np.clip(r_t2, -6.0, 6.0))
        cmd.left_wheel = left_wheel_T
        cmd.right_wheel = right_wheel_T
        self.cmd_pub.publish(cmd)


def main():
    rclpy.init()
    node = WheelLegController()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
