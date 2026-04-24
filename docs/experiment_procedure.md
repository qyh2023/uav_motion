# 实验流程说明

## 实验环境配置

1. 硬件组装
2. PX4 飞控配置，这部分可参考 PX4 官方文档，或相关教程视频。包括：传感器校准（磁罗盘 + 加速度计），驱动器（rotors）编号和转向配置，遥控器通道配置（摇杆校准 + 拨杆模式配置），EKF2参数配置（External Vision 参考来源），等等。
3. Vicon 物体建立，连接通信，测试话题收发，测试位置信息
4. 上位机（本实验目前使用树莓派 4B）Ubuntu 20.04，ROS Noetic 环境配置，Mavros 功能包安装
5. 变形用舵机控制功能包安装
6. Kuka 机械臂实现连续途径点位置控制

## 实验流程

1. 在目前使用的树莓派镜像中，已经有了飞控通信、Vicon 通信、舵机控制等功能包的安装和配置，直接使用即可。这些功能包独立于本仓库 `uav_motion` 所在的飞行夹爪控制工作空间，位于 `home/ubuntu` 下的 `px4_ws` 中
2. 运行 `my_vicon.launch`，**该 launch 文件等价于以下三者的结合**
    -  树莓派与飞控的通信
        ```
        roslaunch mavros px4.launch
        ```
    -  树莓派与 Vicon（动作捕捉系统）之间的通信。
        ```
        roslaunch vicon_bridge vicon.launch
        ```
        启动后，可以通过 `vicon/object_name/object_name` 话题，查看名为 `object_name` 的物体位姿信息
    - 将上述 Vicon 输出的位置信息，发送到 `mavros/vision_pose/pose` 话题，以便飞控进行位置信息的对齐和速度的滤波估计，并将融合后的最终位置信息以 `mavros/local_position/pose` 输出，供后续控制器订阅。
        ```
        rosrun my_vicon my_vicon_node
        ```
        该节点会订阅并输出 Vicon 的原生话题和飞控输出的融合后位置信息，务必检查二者输出数值是否几乎对齐
3. 放置无人机到合适的试验位置，读取位置信息，并在 `waypoint.txt` 中修改合适的目标点
4. 运行 `uav_motion` 下的 `uav_motion_no_sim.launch`，在 `wait for home position` 提示时等待，直到出现位置信息，并提示 `Drone Ready to be armed` 。检查和 Vicon 输出位置是否几乎一致
    ```
    roslaunch uav_motion uav_motion_no_sim.launch
    ```
5. 运行路径生成节点
    ```
    rosrun uav_motion waypoint_generator2.py
    ```
6. 遥控器操作 Arm，然后切换到 Offboard 模式，并随时准备 Emergency Kill
7. **如果遇到 Emergency Kill 的情况，Kill 之后，先将 Arm 打回 Disarm，然后停止 `uav_motion` 下的节点，等待约 5s 以上之后，最后再将 Emergency Kill 重置**

## 参数配置说明

## 航点配置说明

- `waypoint_generator2.py` 由如下航点文件 `waypoint.txt` 进行配置，本质上是一个定时器，只有在检测到主节点状态 `== Tracking` 的时候才开始运作。

    ```
    -0.42, 0.32, 1.0, 0, 7, 5      # point 1
    -0.42, 0.32, 0.60, 0, 14, 6    # point 2
    -0.42, 0.32, 1.0, 0, 23, 3     # point 3
    0.08, -0.70, 1.0, 0, 27, 5     # point 4
    ```
- 假设目前位于位置 `x0,y0,z0,yaw0`, 在定时器启动的第 7s 时刻，发送 `-0.42, 0.32, 1.0, 0` 目标点，并规划无人机用 5s 时间到达，因此到达该点的时刻大约在 12s。
- 因此发送追踪点2的时间最好略大于 12s。在第 14s 发送 `-0.42, 0.32, 0.60, 0` 目标点，并规划无人机用 6s 时间达到，因此达到时间大约在 20s。 如此类推。


