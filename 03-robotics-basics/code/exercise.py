"""基础作业完成前两个函数，进阶作业完成第三个函数。距离 m，角度 rad。"""
import math
from robotics_demo import rotate2d


def optical_to_link(point_optical):
    """理想共原点安装：光学 X右Y下Z前 → link X前Y左Z上。"""
    optical_x, optical_y, optical_z = point_optical
    link_x = optical_z     # 光学前方 → 机体式 X
    link_y = -optical_x    # 光学右方 → 机体式负 Y
    link_z = -optical_y    # 光学下方 → 机体式负 Z
    return link_x, link_y, link_z


def aim_angles(point_reference):
    """输入固定瞄准参考系中的三维点，返回 (yaw, elevation)，均为 rad。"""
    x, y, z = point_reference
    if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(z)):
        raise ValueError("point must be finite")
    horizontal = math.hypot(x, y)
    if horizontal <= 1e-12:
        raise ValueError("target directly above: yaw undefined")
    yaw = math.atan2(y, x)
    elevation = math.atan2(z, horizontal)
    return yaw, elevation


def small_yaw_to_base(point_small, big_yaw, small_yaw, small_offset, big_offset):
    """将小 yaw 中的三维点换到底盘中，返回 (x, y, z)。"""
    x_s, y_s, z_s = point_small

    lx, ly = rotate2d(x_s, y_s, small_yaw)
    p_l = (lx + small_offset[0], ly + small_offset[1], z_s + small_offset[2])

    bx, by = rotate2d(p_l[0], p_l[1], big_yaw)
    return (bx + big_offset[0], by + big_offset[1], p_l[2] + big_offset[2])