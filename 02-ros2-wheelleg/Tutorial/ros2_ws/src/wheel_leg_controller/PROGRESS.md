# 大作业进度（存盘）

环境：Ubuntu 24.04 + ROS2 Jazzy，conda 环境 rm_jazzy；工作区 ~/venom_cpp_basics/training/02-ros2-wheelleg/Tutorial/ros2_ws
启动：终端先 rmros（激活 conda + source ros2 + source install）。
注意：wheel_leg_sim 与 wheel_leg_bridge 不可同时跑（同名话题会交错失稳）。

## 接口契约
- /imu sensor_msgs/Imu：orientation (x,y,z,w)，angular_velocity
- /joint_states JointState：name=right1,right2,left1,left2,rightwheel,leftwheel；position/velocity
- /actuator_cmd rm_msgs/WheelLegCmd：right_phi1,right_phi4,left_phi1,left_phi4,right_wheel,left_wheel；腿 ±6.0、轮 ±2.0
- /cmd_vel Twist：linear.x 目标速度
- 符号约定（教程 bridge）：右轮力矩取负、左轮正；ctrl[4]=right_wheel, ctrl[5]=left_wheel。

## 已完成
- 阶段1 链路：sim 节点 + controller 节点独立 ros2 run，话题通，6 力矩字段正确。
- 阶段2 轮速 PI：订阅 joint_states 轮速 velocity[4]=rightwheel/[5]=leftwheel，kp=1.0 ki=0.0，dt=0.002，wheel_radius=0.06；倒地打滑，闭环精度待站住后回校。
- 阶段3 腿长闭环：
  - vmc.py：FiveLinksParam 五连杆正运动学 + VMC 雅可比力矩映射（纯数学，无 mujoco）；连杆 l1=l4=0.075, l2=l3=0.14, l5=0.08。
  - controller.py：左右各一 FiveLinksParam；L0_pid kp=700 ki=0 kd=5 max_out=150 max_i=0；target_length=0.10 m；F_0 = 4/cos(theta) + F_0_ctrl，限幅 ±100；T_p=0（LQR 未接）；VMC 输出 T1,T2 限幅 ±1.8。
  - 验收：/actuator_cmd 前4腿力矩非0且稳定，无 import 报错；腿长精度待站住后验。
  - package.xml 已补 <exec_depend>numpy</exec_depend>。
  - controller.py.stage2.bak 为阶段2备份。

## 下次从这里开始：阶段4 LQR 平衡（必做）
- 读本队文件：~/venom_cpp_basics/training/02-ros2-wheelleg/Wheel_Leg/LQR_VMC/lqr_update.py（状态更新 + K 矩阵多项式）；对照 robot_control_main.py 的 control_left_leg/control_right_leg。
- 要接进控制器：IMU pitch/gyro_pitch/gyro_yaw + 轮里程计(common_motor_pos/speed) 做状态更新；由 K[0..11] 算 T_p（腿摆力矩）与 wheel_T（轮力矩）。
- 阶段4 验收：原地平衡 ≥5s，pitch 偏差 <10°。
- 移植坑（教程明示）：
  1. vmc 里 last_L_0/last_phi_0/last_alpha 当行更新，d_L_0 等恒为 0，照原样保留，不要修。
  2. x_b_set 不能每步都写：只在运动时跟随当前位移，站桩冻结；否则 x_b-x_b_set≡0，位置环失效，车会匀速滑走不收敛。
- 阶段5 加分：平衡下跟踪 /cmd_vel；加速度爬坡限幅（util/climb_traj.py VelocityRampFilter）；抗扰；/joy 手柄（ros-humble-joy 对应 Jazzy 包名待查）。
- 提交物：包 colcon build 通过；README.md（控制结构、K/参数来源、实测平衡时长与 pitch 曲线）；10-20s 录屏或 ros2 bag（/imu /joint_states /actuator_cmd）。

## 待回校（站住后）
- 阶段2 轮速 PI 增益与轮半径；阶段3 腿长 PID 增益；右轮曾顶到 ±2.0 限幅（倒地打滑负载不对称）。

## 阶段4 完成（2026-12-14）
- 新增 lqr.py：LqrController，states_update + calc_k_matrix_from_poly（12 维 K 多项式插值）；leg_torque_p / wheel_torque 两路力矩。
- controller.py 已接 LQR：左右各一 lqr 对象；里程计共模 (left-right)/2，左腿 +common_*、右腿 -common_*；x_b_set 站桩冻结；v_set=current_v（阶段4 站桩为0）。
- 轮力矩：左轮 -wheel_T、右轮 +wheel_T，限幅 ±1.5；腿力矩左腿取负、右腿取正。
- pitch/gyro_pitch 按主循环口径取负后喂 LQR。
- 未接：离地保护 ground_detection、yaw 环（阶段5）。
- 实测：站桩 312s 未摔，pitch≈0.12°，无滑动。阶段4 验收通过。
