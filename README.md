# UAV_Motion

本仓库建立在 [zhengyuxiang/UAV-Motion](https://github.com/zhengyuxiang/UAV-Motion) 的基础上，使用了原仓库中基于 Minimum-snap 的路径生成、适用于 PX4 飞控的控制器逻辑等，修改了控制器细节、运动规划等，并主要应用于 FlyingGripper 这一工作。

## 编译说明

1. 参考原作者的文档[README_original](./docs/README_original.md) 的 [Installation](./docs/README_original.md#installation) 说明，主要是从其他仓库下载依赖工具包，第三步的 `uav_motion` 替换成本仓库即可
2. 原仓库的bug：编译时显示引用缺失的问题，修改 `mavros_controllers\geometric_controller\CMakeLists.txt` 这一文件，在 `find_package` 和 `catkin_package` 区块中加上 `controller_msgs`

## 实验流程

参考 [实验流程说明文档](./docs/experiment_procedure.md)

## 更新记录

参考 [更新记录文档](./docs/update_log.md)

## 参考和致谢

- 论文 FlyingGripper 正在返修中，待后续更新
