# 智能避障小车（OpenMV + STM32 四麦轮）

基于 **STM32F103C8T6（KPZ-STM32）** 执行层与 **OpenMV Cam H7 Plus** 视觉决策层的单传感器闭环智能小车项目资料库，包含**避障主程序**、**双线循迹程序**与**整机 STM32 底层控制源码**。

## 目录结构

- [智能避障小车技术报告.md](智能避障小车技术报告.md) — 整体方案、硬件组成与原理、通信协议、视觉识别及控制程序流程图
- `src/`（OpenMV 视觉脚本与上位机调试工具）
  - [src/openmv_avoid.py](src/openmv_avoid.py) — OpenMV H7 Plus 独立避障主程序（实测通过）
  - [src/openmv_line_track.py](src/openmv_line_track.py) — OpenMV 双线黑胶带循迹脚本（`@L` 协议）
  - [src/openmv_comp.py](src/openmv_comp.py) — OpenMV 通用循迹执行脚本（`@V` 协议）
  - [src/robot_host.py](src/robot_host.py) — PC 端串口联调工具（可直接驱动麦轮/机械臂）
- `firmware/`（STM32F103C8T6 整机底层源码）
  - `firmware/Core/Inc/` & `firmware/Core/Src/` — 完整 C 源码（`main.c`、`exec_srv.c`、`zmotord.c`、`line_track.c`、`cube_pick.c`、`robot.c`、`servo.c`、`protocol.c`、`bsp_pwm.c`、`cfg_store.c`）
  - [firmware/CALIBRATION.md](firmware/CALIBRATION.md) — 硬件引脚映射、麦轮电机极性与机械臂标定记录
