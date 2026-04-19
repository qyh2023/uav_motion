# 实验流程说明

## 实验环境配置

1. 硬件组装
2. PX4 飞控配置，这部分可参考 PX4 官方文档，或相关教程视频。包括：传感器校准（磁罗盘 + 加速度计），驱动器（rotors）编号和转向配置，遥控器通道配置（摇杆校准 + 拨杆模式配置），EKF2参数配置（External Vision 参考来源），等等。
3. Vicon 物体建立，连接通信，测试话题收发，测试位置信息
4. 上位机（本实验目前使用树莓派 4B）Ubuntu 20.04，ROS Noetic 环境配置，Mavros 功能包安装
5. 变形用舵机控制功能包安装
6. Kuka 机械臂实现连续途径点位置控制

## 实验流程

1. 在目前使用的备份镜像中，已经有了飞控通信、Vicon 通信、舵机控制等功能包的安装和配置，直接使用即可。
    - 这些功能包独立于本仓库 `uav_motion` 所在的飞行夹爪控制工作空间，位于 `home/ubuntu` 下的 `px4_ws` 中
2. 运行 mavros launch 实现与飞控的通信
3. 运行 Vicon 相关节点实现位置信息的转发
4. 放置无人机到合适的试验位置，读取 Vicon 位置信息，并在代码中修改合适的位置追踪点
5. 运行 `uav_motion` 下的 `uav_motion_no_sim.launch`，等待 `wait for home position` 提示，直到出现位置信息；检查和 Vicon 输出位置是否几乎一致
6. 运行 `uav_motion` 下的 `waypoint_generator2.py`
7. 遥控器操作 Arm，然后切换到 Offboard 模式，并随时准备 Emergency Kill

## 参数配置说明

## 航点配置说明
