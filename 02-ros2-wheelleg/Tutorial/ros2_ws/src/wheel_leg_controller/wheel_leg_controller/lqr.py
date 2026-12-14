# LQR 状态更新 + K 矩阵多项式拟合（纯数学，无 mujoco）
# 移植自队里 lqr_update.py；K 系数为按腿长 L_0 插值的 12 维多项式。
import numpy as np

# 腿长 0.09m-0.17m 范围内，由 Matlab LQR 整定后多项式拟合得到的系数
# 每行: coe[0]*L^3 + coe[1]*L^2 + coe[2]*L + coe[3]
POLY_COEFFICIENT = np.array([
    [             635.852855,            -133.635363,             -50.923516,               0.387987],
    [            1967.300994,           -1494.178758,             344.621817,             -13.691384],
    [             112.968771,             -29.467594,              -8.645454,               0.276152],
    [             302.569026,            -241.898339,              57.949493,              -2.113770],
    [             313.900380,            -111.142936,               4.229136,              -1.153871],
    [             906.946695,            -576.201838,             119.175430,              -5.726742],
    [             397.606417,            -145.981712,               8.759654,              -1.773861],
    [            1426.561369,            -835.355111,             161.339682,              -7.470983],
    [             214.431806,             -85.604193,              -5.658215,               6.843320],
    [            -809.213632,             229.580360,              26.905963,               7.722442],
    [               6.319481,              -2.298235,              -1.392479,               0.830905],
    [            -144.708159,              57.133242,              -3.309786,               1.121277],
])


class LqrController:
    def __init__(self, dt):
        self.dt = dt
        self.x_set = 0.0
        self.v_set = 0.0

        # 机器人状态
        self.x_b_set = 0.0
        self.phi = 0.0          # 机体俯仰角 (Pitch)
        self.d_phi = 0.0        # 机体俯仰角速度
        self.theta = 0.0        # 摆杆与机体的相对夹角
        self.d_theta = 0.0      # 相对角速度
        self.w = 0.0            # 车轮转速
        self.v_b = 0.0          # 机体线速度估计
        self.v_b_whole = 0.0    # 整体平均线速度
        self.x_b = 0.0          # 机体位移

        # LQR K 矩阵（按当前腿长多项式计算）
        self.K = np.zeros(12)

    def states_update(self, leg_flag, five_links, pitch, gyro_pitch,
                      motor_pos, motor_speed, wheel_radius):
        """
        更新 LQR 状态量。
        :param leg_flag: 0 = 右腿, 1 = 左腿
        :param five_links: 对应腿的运动学对象（提供 theta, d_theta, L_0）
        :param pitch: IMU pitch（已对齐主循环符号口径）
        :param gyro_pitch: IMU pitch 角速度（同口径）
        :param motor_pos: 同侧轮位置 rad
        :param motor_speed: 同侧轮速度 rad/s
        """
        self.phi = pitch
        self.d_phi = gyro_pitch
        self.theta = five_links.theta
        self.d_theta = five_links.d_theta

        # 左右电机安装反向：同一方向运动时参数标志一致
        if leg_flag == 0:  # right
            self.w = -motor_speed
            self.x_b = -motor_pos * wheel_radius
        elif leg_flag == 1:  # left
            self.w = motor_speed
            self.x_b = motor_pos * wheel_radius

        self.v_b = self.w * wheel_radius
        self.v_b_whole = self.v_b

    def calc_k_matrix_from_poly(self, L_0):
        """按当前虚拟腿长 L_0 多项式插值得到 12 维 K。"""
        for i in range(12):
            self.K[i] = self._poly_calc(POLY_COEFFICIENT[i], L_0)
        return self.K

    @staticmethod
    def _poly_calc(coe, length):
        # 霍纳法则: ((c0*L + c1)*L + c2)*L + c3
        return ((coe[0] * length + coe[1]) * length + coe[2]) * length + coe[3]

    def leg_torque_p(self):
        # 腿摆力矩 T_p：K1 theta + K3 d_theta + K5(x_b-x_b_set) +
        #              K7(v_b_whole-v_set) + K9 phi + K11 d_phi
        return (self.K[1] * (self.theta - 0.0)
                + self.K[3] * (self.d_theta - 0.0)
                + self.K[5] * (self.x_b - self.x_b_set)
                + self.K[7] * (self.v_b_whole - self.v_set)
                + self.K[9] * (self.phi - 0.0)
                + self.K[11] * (self.d_phi - 0.0))

    def wheel_torque(self):
        # 轮力矩 wheel_T：K0 theta + K2 d_theta + K4(x_b-x_b_set) +
        #                K6(v_b_whole-v_set) + K8 phi + K10 d_phi
        return (self.K[0] * (self.theta - 0.0)
                + self.K[2] * (self.d_theta - 0.0)
                + self.K[4] * (self.x_b - self.x_b_set)
                + self.K[6] * (self.v_b_whole - self.v_set)
                + self.K[8] * (self.phi - 0.0)
                + self.K[10] * (self.d_phi - 0.0))
