# DJI 电机自检与 GM6020 上板检查

## CAN BSP 独立主机自检

```powershell
python tests/run_can_selftest.py --cxx D:\mingw64\bin\g++.exe
```

直接编译生产 `bsp_can.cpp`，由 `tests/can_host/stm32f4xx_hal.h` 和 `test_can.cpp` 替换 HAL、寄存器和 CMSIS 边界。各组测试在独立进程中运行，避免注册表及 bus-off 历史状态相互影响；不修改生产源码或调用真实 CAN 硬件。

覆盖双总线过滤器、通知及初始化失败路径，32 项注册容量与原中断状态恢复，同 ID 跨 CAN 隔离、同总线多接收者、未匹配/扩展/远程帧筛除、FIFO 排空和读取失败退出；发送覆盖 1～8 字节与零填充、非法长度、邮箱满、提交失败、恢复重试、临界区内提交、提交/完成独立计数；错误覆盖三个邮箱、FIFO0 溢出、不重复计数和保留其他错误位；巡检覆盖双总线 bus-off 边沿、恢复后再次进入，以及 LEC 1～6 的保存和 0/7 不覆盖历史记录。

测试验证软件行为及中断屏蔽接口的使用，不模拟 RTOS 任务切换、真实中断时序、自动恢复时序或总线负载。bus-off 与 LEC 使用周期采样，可能漏过两次采样间的状态变化。接口沿用启动阶段注册、有效 CAN1/CAN2 句柄、有效回调/缓冲区和合法标准 ID 的约定；发送支持 1～8 字节、不排队，返回成功表示提交到邮箱。

`tests/host_include/stm32f4xx_hal.h` 只为现有电机控制测试提供最小句柄类型，适配 BSP 头文件直接包含 HAL 的变化；它不替代上述 CAN 专用测试边界。

## DJI 电机自检

主机自检直接编译独立的 `dji3508.cpp`、`dji6020.cpp`、各自控制模块及 PID/IIR，仅替换 CAN 收发、时间读取与 CMSIS 中断接口。它不验证硬件接线或真实中断时序，也不接入 STM32 固件构建。

在工程根目录运行：

```powershell
python tests/run_dji_motor_selftest.py --cxx D:\mingw64\bin\g++.exe
```

覆盖全部合法编号和槽位、反馈正负值、报文识别、原始电流限幅及截断、GM6020 保留槽位、输出轴换算、首次反馈位置为零、正反向跨零、独立 PID 历史、零速度制动、5 ms 超时边界、恢复和接收注册失败。

两套控制模块同时链接运行，检查实际配置的分组报文、发送失败后继续其他组和下周期重试。另在 `build/host_tests` 生成仅替换配置表的控制源码副本，验证同型号同编号跨 CAN 隔离、交错配置及多个控制组；生产源码保持原样。纯协议测试只提供协议目录和标准库头文件。

入口运行 `test_dji3508_protocol.cpp`、`test_dji6020_protocol.cpp`、`test_dji_split.cpp`。旧 `test_dji_motor.cpp` 保留为历史测试，不再由此入口编译。生成的程序放在已忽略的 `build/host_tests`。

当前固件配置：CAN1 上 3508 编号 1～4、减速比 19.2；GM6020 编号 5、6、减速比 1。CAN 和 PID 参数分别在两个控制模块的 `Motor_Configs` 中。位置反馈为输出轴累计 `rad`，首帧建立零点；速度为输出轴 `rpm`。主机自检通过后仍需上板确认反馈、速度跟随和实际 CAN 负载。

## DM4310 跨 CAN 自检

```powershell
python tests/run_dm4310_selftest.py --cxx D:\mingw64\bin\g++.exe
```

编译真实 DM4310 协议、控制和 PID/IIR，仅替换 CAN、时间和 CMSIS 边界。在构建目录生成配置表副本：CAN1、CAN2 各一台控制 ID 为 `0x05`、反馈 ID 为 `0x15` 的电机，分别使用不同 PID 参数；固件配置表保持原样。

覆盖接收注册、反馈快照和目标隔离、速度 PID、MIT、失能/使能、清错及提交失败重试、每拍每台一帧、50 ms 超时边界及单台反馈恢复。本机测试不能证明真实总线时序或电机响应。

## SMC 与云台控制自检（历史版本）

以下云台测试、默认值和上板步骤属于旧接口版本；云台源文件当前已移除，测试尚未迁移，不能作为本次独立 DJI 模块的验证入口。

```powershell
python tests/run_gimbal_selftest.py --cxx D:\mingw64\bin\g++.exe
```

直接编译真实 SMC、云台、电机驱动、滤波和数学代码，仅替换 CAN、时间与 CMSIS 边界。
覆盖 SMC 解析值、正负制动、幂次/线性段拼接、限幅、无效参数、目标归一化、
角度跨零最短路径、积分累积、5 ms 超时边界与恢复、无效目标和控制掉拍。
可加 `--trace build/host_tests/gimbal_trace.tsv` 保存每拍时间、角度、积分、总输出和驱动电流，
用于重构前后的逐拍对比；浮点值使用十六进制格式保存，避免小数打印精度掩盖差异。

控制代码分工：

- `User_File/Application/Gimbal/gimbal_config.h`：集中设置电机 ID、方向、启动目标、滤波、积分及 SMC 参数。
- `alg_smc.h/.cpp`：只做 SMC 计算；调用 `Init(config)` 后，使用 `Calculate(error, error_rate)` 的返回值。没有上次输出缓存或积分状态。
- `gimbal.h/.cpp`：处理反馈、单位和方向换算、速度滤波、积分抗饱和、最终限幅及电流目标；运行状态收在文件内部。
- `Motor_Task` 调用 `Gimbal_Init()`、`Gimbal_Update()`；修改目标用 `Gimbal_Set_Target_Angle_Deg()`，同样由控制任务调用。
- USB 等其他任务调用 `Gimbal_Get_Debug_Snapshot()`；仅在返回 `true` 时使用数据。

## 旧云台版本上板默认值

- CAN1 创建四个 3508（ID 1～4）和两个 GM6020（拨码 ID 5、6）。主机自检中的 ID 是协议测试样例，与此上板配置独立。
- GM6020 的速度 PID 在 `System_Init()` 中：ID 5 为 15/0/0，ID 6 为 0/0/0。被云台接管的电机使用直接电流控制，不经过速度 PID。
- `Gimbal_Config::Motor_Id` 当前为 5，方向为 +1，启动目标为 0°。单圈绝对角度由 `Ecd` 换算，0° 对应编码器零位，主控复位不会改变这个对应关系；它尚不是安装后的机械零点。
- 当前 SMC：`C=4`、`K=8`、`Epsilon=0`、`Phi=0.2`、`J=12.5`、`P=21`、`Q=27`、线性段 ±1°；SMC 与最终总输出共用限幅 ±2000。
- 积分增益为 50、积分限幅 ±500；速度滤波截止频率为 0（旁路）。首拍、反馈超时或控制掉拍超过 5 ms 时重新计时、清积分并对齐滤波。
- `Motor_Task()` 中 `gm6020_target_rpm[0/1]` 对应 GM6020 ID 5/6，初始均为零；仅给未被 Gimbal 接管的电机设置速度目标。
- USB 当前通过 `Attitude_Get_Snapshot()` 输出同一帧的六项 IMU 数据：`Roll,Pitch,Yaw,GyroX,GyroY,GyroZ`。前三项为 VQF 解算的姿态角（度），后三项为安装机体系角速度（未扣零偏，度/秒）；当前 `Face_Down=false`，正常摆放，三轴与传感器轴一致。保留三位小数，格式为 `data:...`，每 5 ms 尝试发送一次，姿态无效或样本过期时不输出。
- `Get_Out_Current()` 和反馈 `Torque_Current` 都是原始数值。GM6020 控制指令 ±16384 对应 ±3 A；此控制比例不能直接当成反馈电流换算比例。

## 旧云台版本实机验证记录

1. 确认 GM6020 固件 >= 1.0.11.2，在 RoboMaster Assistant >= 2.7 打开电流环开关，并核对 CAN1 接线和拨码 ID。
2. 调用 `Get_Feedback_Snapshot()` 观察 ID 5、6：`Received` 应为真，`Sequence` 持续增加，角度与 rpm 更新。ID 5/6 的反馈地址应为 `0x209/0x20A`。
3. 核对 `0x2FE` 控制帧：ID 5 用字节 0/1，ID 6 用字节 2/3，后四字节为零。被云台接管的电机电流随误差和转速变化，另一台当前保持零输出；长时间断点暂停会影响 1 ms 调度。
4. 核对绝对角度、正方向和目标位置。跨过 8191/0 时显示角度在 360°/0° 之间回绕，控制误差应选择短路径；主控复位后，同一物理位置仍应对应相同读数。
5. 验证目标角度保持、正反转、反馈超过 5 ms 未更新时零输出，以及反馈恢复后积分重新从零开始。修改被接管电机的速度 PID 或 `gm6020_target_rpm` 不会改变其直接电流控制律。
6. 验证原有 3508 控制，并观察 `motor_task_period_s`、`motor_task_overrun_count`、`can_tx_drop_count` 和 `can_bus_off_count`。所有六台都接入时需复核 1 Mbps 总线实际负载。

本次自动验证未烧录、驱动电机或完成上述实机检查。

## BMI088 正常摆放坐标自检

```powershell
python tests/run_imu_mounting_selftest.py --cxx D:\mingw64\bin\g++.exe
```

直接编译生产使用的安装坐标变换和 VQF，检查正常摆放重力下带小水平扰动的多组启动姿态、滤波器复位、传感器/安装坐标零偏往返及正反向偏航。此主机自检不模拟真实 BMI088 噪声或板上安装方向；需上板确认 USB 的角速度轴向和云台控制方向。

## 时间戳独立主机自检

```powershell
python tests/run_timestamp_selftest.py --cxx D:\mingw64\bin\g++.exe
```

编译真实 `sys_timestamp.cpp`，以专用 DWT/CMSIS 寄存器替身控制读数和递增步长。另将 C 调用文件按 C11 编译并链接到 C++ 实现，检查公开头文件独立性及 C 链接兼容。

覆盖初始化及使能位、168/84 MHz 换算、独立时间差状态、不足一微秒的周期保留、多次跨零累计、中断状态恢复，以及零延时、微秒/秒忙等循环在普通和跨零情况下的退出条件。替身按读取次数推进计数，只验证软件逻辑，不代表实际延时精度或真实中断时序已经通过验证。

当前实现按整 MHz 主频换算，运行期间保持主频不变；两次绝对时间累计和每个调用方的时间差测量间隔均须小于一个 32 位周期。保留系统服务任务每 1 ms 的累计调用。忙等延时由调用方保证参数合法，单次换算出的周期数须小于 `2^32`；168 MHz 下约为 25.57 秒。

## DT7 独立主机自检

```powershell
python tests/run_dt7_selftest.py --cxx D:\mingw64\bin\g++.exe
```

直接编译真实 `dt7.cpp`，复用主机 CMSIS 替身，在构建目录生成只声明 `huart3` 的串口头文件。测试只替换 UART 注册、时间和 CMSIS 边界，不依赖旧底盘或云台。

覆盖固定 USART3 绑定、未接收状态、四通道位拼接、中心转换、±660 边界、每一路越界和错误长度不更新旧数据、左右拨杆编码、鼠标有符号极值、键盘完整 16 位、保留字段、BSP 缓冲复用、快照独立性、100 ms 超时边界、保留最后数据及重新接收恢复。当前驱动不包含 `Sequence`，拨杆和鼠标按键原样保存。

此测试验证软件行为。实际摇杆方向、物理左右拨杆、键盘位图、USART3/DMA 接收和真实中断时序仍需上板确认。

## DT7 底盘控制主机自检（历史版本）

底盘源文件已移除，以下入口尚未迁移到新的 `DT7_Init()` 接口，保留为历史测试说明。

```powershell
python tests/run_chassis_selftest.py --cxx D:\mingw64\bin\g++.exe
```

直接编译真实 `chassis.cpp` 和 `dt7.cpp`，仅替换 UART 接收入口、时间和 CMSIS 边界。
覆盖遥控未连接、前后/横移/旋转映射、半杆、中心死区、输入限幅、轮位和方向映射、
拨杆停车、100 ms 超时边界及恢复、组合运动的四轮转速上限。
主机自检不能确认实物摇杆通道、拨杆名称、电机方向、UART/DMA 或真实调度时序。
