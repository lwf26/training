# 速度爬坡滤波器（线性加减速限幅），移植自队里 util/climb_traj.py
import numpy as np


class VelocityRampFilter:
    def __init__(self, dt=0.002, accel_rate=0.8, decel_rate=1.4):
        """
        :param dt: 控制周期 s
        :param accel_rate: 最大加速度 m/s^2
        :param decel_rate: 最大减速度 m/s^2
        """
        self.dt = dt
        self.accel_rate = accel_rate
        self.decel_rate = decel_rate

    def update(self, current_v, target_v):
        """按加/减速限幅把 current_v 平滑跟踪到 target_v，返回滤波后期望速度。"""
        # 目标绝对值大于当前且方向相同（或当前接近 0）视为加速，否则减速
        if abs(target_v) > abs(current_v) and target_v * current_v >= 0:
            ramp_rate = self.accel_rate
        else:
            ramp_rate = self.decel_rate

        max_step_size = abs(self.dt * ramp_rate)
        full_step = target_v - current_v
        step = np.clip(full_step, -max_step_size, max_step_size)
        out_v = current_v + step

        # 死区：目标为 0 且当前极小时直接清零，防止浮点精度原地蠕动
        if abs(out_v) < 0.001 and target_v == 0.0:
            out_v = 0.0
        return out_v
