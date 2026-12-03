# STSPIN32G4 电机控制算法

本仓库以同学提供的 `V3_TEMP` 工程为起点，用于后续改进电机控制算法。首次提交保存了原始固件源码、构建依赖和配套控制框图，可用于对比后续改动。

- [电机控制代码](V3_TEMP/MotorControl/) 包含 FOC 电流环、速度控制、启动流程和转子位置观测器。
- [固件 Makefile](V3_TEMP/Makefile) 是构建入口。在 `V3_TEMP` 目录中使用 GNU Make 和 `arm-none-eabi` 工具链构建。
- [控制框图（PDF）](控制框图/V3_TEMP-控制框图.pdf) 与 [LaTeX 源文件](控制框图/V3_TEMP-控制框图.tex) 随工程保存。

## RoboMaster M3508 P19 与 R010

这块板的 U、V、W 三路均选择 **0.010 Ω**。原 MN501 板使用 0.002 Ω，默认构建仍对应原板。下面的 M3508 命令都从 `V3_TEMP` 目录执行。

| 项目 | M3508 配置与口径 |
|---|---|
| 初始电机模型 | 厂家标称相电阻 0.194 Ω、相电感 97 µH、7 对极。首次设计令 Ld、Lq 均为 97 µH，可独立替换为实测增量电感。 |
| 转速与减速器 | 算法使用减速器前的转子机械转速。输出轴转速乘以 3591/187 才是转子转速；电角速度再乘 7。 |
| 当前采样模型 | 按已有 1 kΩ、30 kΩ/30 kΩ 偏置网络及 ×16 PGA 计算，有效增益为 15，理论零点约 2048 码、约 5.37 mA/码。该换算依赖实板的偏置网络。 |
| 初始电流环 | 目标带宽 300 Hz。由标称 R、L 推得 Kp 约 0.183 V/A、Ki 约 365.7 V/(A·s)。实际带宽须由闭环扫频确定。 |

厂家电机参数见 [DJI M3508 P19 使用说明，第 13 页](https://cdn-hz.robomaster.com/robomasters/public/document/RoboMaster%20M3508%20P19%20Brushless%20DC%20Gear%20Motor.pdf#page=13)。3508 的参数入口在 [motor_3508_config.h](V3_TEMP/Application/Config/motor_3508_config.h)。

### 六步开环试转

```powershell
mingw32-make BOARD_R010=1 MOTOR_3508=1 SIX_STEP_JOG=1 release
python Tools/six_step_jog.py COM6
python Tools/six_step_jog.py COM6 --run
```

烧录目录名含 `-r010-six-step-3508` 的 `STSPIN32G4.hex`。第一条串口命令只读状态。松开扫频时的锁轴夹具，让电机空载，使用限流电源，再执行带 `--run` 的命令。

固件以 10 kHz PWM 做六步换相，每步一路 PWM、一路回流、一相悬空。先对齐再加速，目标输出轴约 9.3 rpm。一次最长 1.9 秒，接到停止指令、200 ms 未收到心跳、母线采样失效或驱动故障时关断功率桥。该模式不做三相电流校准或闭环限流，保留 STSPIN32G4 的 VDS 和硬件 Break 保护。串口回报的转速是换相给定，实际是否转动需看输出轴。

### 1. 检查电流采样

```powershell
mingw32-make BOARD_R010=1 MOTOR_3508=1 COMMISSION_ADC=1 release
```

使用目录名含 `-r010-adc-3508` 的固件。该固件保持功率桥关闭。烧录后运行 `python Tools/uart_jog.py COM6 --adc`，读取首帧、首个故障帧和后续采样的母线、U、V、W 原始码。先验证校准完成、三相零点具备双向测量余量。若某相贴近 0 或 4095，应先解决该通道的偏置或采样问题。串口工具使用 pyserial。

`python Tools/uart_jog.py COM6 --pads` 可读上电关桥时的 W 相输入 PA1、偏置参考 PA3、OPAMP1 内部输出和通过空置 PA2 的输出。

### 2. 重扫固定轴电流环

```powershell
mingw32-make BOARD_R010=1 MOTOR_3508=1 CURRENT_SWEEP=1 release
```

使用目录名含 `-r010-sweep-3508` 的固件。该模式直接使用工程的 FOC 电流 PI 与 SVPWM，电角度固定，速度环和 HSO 不参与。固定转子，并将转子 d 轴对齐定子 α 轴后，两个测试方向才对应转子 d/q；转子只锁住、未定向时，应把结果解释为两个正交定子方向的响应。

此构建在同一触发沿采样 U、V。U 由 OPAMP3 经原理图空置的 PB1 进 ADC1，V 由 OPAMP2 内部进 ADC2。W 按三线电机的 `iW = -iU - iV` 重建，参与三相电流保护。零点校准与 ADC 贴轨检查应用于两路实测值。这个接法要求 PB1 未连接其他电路。

三相采样链都正常时，可追加 `CURRENT_PAIR=1`。与 `CURRENT_SWEEP=1` 搭配时默认启用 `SWEEP_CENTERED_CURRENT=1`，构建目录以 `-center-3508` 结尾。固件在功率桥关闭时采集 1024 帧，对早 U、早 W、中 V、中 W、晚 U 五个采样位置分别求零点。扫频反馈用早、晚 U 换算电流的平均值估计中间时刻的 U，中 V 和中 W 直接测量。这样可消除 U 电流在两次采样间呈线性变化时的一阶时间偏差。五笔原码都检查贴轨，每笔换算电流都按同一个 1.5 A 限值检查。转折或快速开关纹波会给 U 的时间插值带来误差。可用 `python Tools/uart_jog.py COM6 --adc` 查看 ADC 状态、校准帧数和三相原码。

复现先前的 `CURRENT_PAIR=1` 测试可显式指定 `SWEEP_CENTERED_CURRENT=0`。这一档取同时采样的两相，按三线电机的电流和重建第三相。

```powershell
python Tools/current_sweep.py COM6
python Tools/current_sweep.py COM6 --adc
python Tools/current_sweep.py COM6 --run --rotor-locked --csv m3508_sweep.csv
```

前两条命令分别读取状态和原始 ADC 校准记录。带 `--run` 的命令在校准通过、驱动就绪时，依次向两个轴施加 **0.10 A 峰值**正弦小信号，d 轴直流偏置为 **0.30 A**。每轴 8 个目标频点覆盖 75–1800 Hz，每个频点先稳定 1024 帧，再记录 1024 帧。CSV 记录与采样时钟对齐后的实际频率、同轴幅值比、相位和交叉轴增益。客户端报告相对单位增益的 −3 dB 交点所在频段。任一相电流达到 1.5 A，或驱动故障、心跳超时、供电或采样异常，会终止测试。重新读取相同结果可用 `--read-bins`。要对比其他设计带宽，构建时可追加 `CONTROL_CURRENT_BANDWIDTH_HZ=...`（单位 Hz）。

### 3. 填入实机模型

电流环参考到电流的幅相响应，用于验收所选 PI 带宽。相电阻、两轴电感和永磁磁链分别由稳态电压电流、已知转子方向下的相阻抗、开路滑行线反电动势测出。工程提供[测量记录辨识工具与 CSV 格式](V3_TEMP/Tools/identify_motor.md)。正常 HSO 驱动需要在 3508 配置中填写磁链、转子速度边界和观测器容差。启动及速度环设置还需在实际负载下验证。M3508 构建不加载原 MN501 的阻抗补偿表。

### 一次运行测电流环和端口阻抗

```powershell
mingw32-make BOARD_R010=1 MOTOR_3508=1 CURRENT_SWEEP=1 CURRENT_PAIR=1 M3508_BENCH=1 release
python Tools/m3508_bench.py COM6 --run --rotor-locked --csv m3508_bench.csv
```

烧录本次构建目录中的一体化固件，默认目录以 `-sweep-bench-center-3508` 结尾。机械锁轴并使用限流电源。程序先测 0.12、0.23、0.34 A 三个平台，再用 0.10 A 峰值测两轴 12 个频点，覆盖约 15～1800 Hz，最后每轴用 0.15 A 峰值重复 300、450、700 Hz，交流测试的 d 轴偏置为 0.20 A。每段分别保存两个测量半窗，CSV 包含电流、PI 指令电压、板载 ADC 端电压及交叉轴电流，直流平台另存 `_dc.csv`。`--read-bins` 可从关桥后的板上读取已完整采集的段。功率桥关闭时，串口 `!RST` 加换行可请求主控软件复位。

端电压按工程中的分压比、时序和 RC 时间常数修正。程序仅在两半窗以及多个频点的质量合格时报告端口电阻和测试方向的增量电感初估。转子磁极方向未校准时，两个测试方向属于固定定子坐标。1 V 电压上限、1.5 A 相电流保护和串口心跳沿用锁轴扫频设置。

宽频测试可在构建命令中追加 `M3508_LOW_SIGNAL=1`，生成目录名含 `-sweep-bench-low` 的低激励镜像。三个直流平台分别为 0.060、0.115、0.170 A，交流期间定子 α 轴偏置为 0.100 A。两轴扫频给定峰值为 0.050 A，三个重复阻抗点的给定峰值为 0.075 A。频点与采样窗口同上。CSV 记录每个频点的实际给定，上位机仍按同一端电压分辨率、实测电流和重复性要求判断 R、L 是否可用。

在低激励构建命令中追加 `M3508_BANDWIDTH_FINE=1`，可细测电流环的 −3 dB 带宽。两轴各测约 15、59、66、73、81、88、95、103、110、125、147、300 Hz，再采原有的三个阻抗频点。上位机用实际激励频率报告带宽区间，沿用原有 PI、幅值和窗口。一次锁轴测量约 14 秒，SWD 镜像的目录名含 `-sweep-bench-low-fine-swd-center-3508`。

要对比 300 Hz 附近的跟随能力，在低激励细扫命令中再加 `M3508_BANDWIDTH_300=1`，让原 PI 和新 PI 共用同一组频点。先构建原 PI 对照镜像，再追加 `M3508_PI_TUNED=1` 构建新 PI 镜像。两者的 SWD 目录分别含 `-fine-target300-swd-` 和 `-fine-target300-pituned-swd-`。两组都以 0.05 A 峰值扫频，在 265、285、300、325、355 Hz 附近加密测点。新 PI 的定子 α、β 轴 Kp 分别为 0.05240、0.06710 V/A，由锁轴电感 27.8、35.6 µH 和 300 Hz 目标计算；Ki 分别为 1600、1150 V/(A·s)，依据小信号扫频时实测电流对 PI 输出电压的响应选取。上位机可在关桥时读回四个系数，扫频 CSV 也记录实际系数。

### 双 ADC 采样一致性

在 `V3_TEMP` 下构建带原始样本记录的 300 Hz 新 PI 固件。多出的记录缓冲占用约 12 KB RAM。

```powershell
mingw32-make BOARD_R010=1 MOTOR_3508=1 CURRENT_SWEEP=1 CURRENT_PAIR=1 M3508_BENCH=1 M3508_LOW_SIGNAL=1 M3508_BANDWIDTH_FINE=1 M3508_BANDWIDTH_300=1 M3508_PI_TUNED=1 SWEEP_SWD=1 M3508_ADC_AUDIT=1 release
```

每帧在早、中、晚三个时刻分别采 U/W、V/W、U。工具用五个位置各自的校准零点换算安培，在中间时刻计算三相和 `r = (U早 + U晚)/2 + V中 + W中`。轮换三个相名，三相和相同。这个量对共同的增益偏差和相互抵消的读数误差都不敏感。另存的 `U晚 − U早` 跨两个采样间隔，`W中 − W早` 跨一个间隔，两者都包含真实的绕组电流变化。

校零后最多保存 32 帧关桥样本。带电时每段在稳定过程、前半采集窗、后半采集窗各分四层，每层预选一帧。完整扫频共取 396 帧。报告按关桥、直流、两轴交流和距理想 PWM 比较边沿的时间分组，给出样本数、三相和的中位数及绝对值分布。关桥样本另报五个位置的中位数和中位绝对偏差。边沿距离来自定时器；分析电流变化与实际开关瞬态需要额外参照。故障触发帧单列。分位数只描述抽取的样本。

旧记录中有 `CUR1` 故障帧时，可以直接离线回放。使用带记录功能的固件，锁轴扫频结束或中止、功率桥已关闭后，可用配套 ELF 导出新记录。`--stlink` 只请求状态和已有采样，输出文件须为新文件。

```powershell
python Tools/adc_sampling_audit.py --replay resistance.json
$elf = '.\build-v3-formal-pwm30000-ctrl20000-pair1-vscan5-scdefault-r010-sweep-bench-low-fine-target300-pituned-adcaudit-swd-center-3508\STSPIN32G4.elf'
python Tools/adc_sampling_audit.py --stlink $elf --output adc_audit.json
python Tools/adc_sampling_audit.py --replay adc_audit.json
```

### M3508 静止高频注入寻轴

在 R010 板上给静止的 M3508 绕组施加短时交变电压，估计低电感轴相对于定子 α 轴的电角度（按 180° 取模）。转子可以自由放置，也可以固定以便重复对照。自由轴在注入期间可能轻微移动。这个模式只使用固定定子方向的电压激励，完成后自动关桥。

默认载波约 1027 Hz，电压矢量指令峰值为 0.12 V。构建参数 `AXIS_PROBE_CYCLES` 可取 `21`、`35`、`55`，在本板分别约为 616、1027、1613 Hz。`AXIS_PROBE_MV` 可取 `120` 或 `180`，单位为 mV 峰值。每个组合单独构建，非默认组合在构建目录的 `-axisprobe` 后附加档位，例如 `-c55-180mv`。主机从板上回包读取实际载波频率和指令峰值。

每相 1.5 A 保护检查五笔原始采样。固件以 αβ、βα、αβ、βα 顺序发出八段平滑起落的脉冲串，合计约 1.09 秒。每段用两路 ADC 采电流，并在 32 个 PWM 位置采集三相实际端电压，按采样时标提取载波分量。

在 `V3_TEMP` 下构建和读取状态。带 `--run` 的命令会给电机通电。

```powershell
mingw32-make BOARD_R010=1 MOTOR_3508=1 CURRENT_SWEEP=1 CURRENT_PAIR=1 SWEEP_SWD=1 M3508_AXIS_PROBE=1 release
$elf = '.\build-v3-formal-pwm30000-ctrl20000-pair1-vscan5-scdefault-r010-sweep-bench-axisprobe-swd-center-3508\STSPIN32G4.elf'
python Tools/m3508_axis_probe.py --stlink $elf
python Tools/m3508_axis_probe.py --stlink $elf --at-rest --run --output axis_probe.json
python Tools/m3508_axis_probe.py --replay axis_probe.json
```

查看四对激励计算出的轴线角度和主电感差，并结合半窗、采样位置和测量分辨率判断可重复性。关桥后手动改变转子位置再测，可以检验估计轴线是否跟随转子。磁极南北以及相对机械基准的绝对角度需要另行验证。

自由轴采集可在 `--run --at-rest` 后追加 `--place-sector 0` 到 `--place-sector 11` 中的一个档位，档位间隔为 30° 定子电角。板子先缓升到 0.60 A，在固定方向保持 0.40 秒后缓降，关桥等待 0.40 秒，再运行上述探针。单独使用 `--run --at-rest` 时只做高频注入。采集文件保存换位期间的实际平均电流、指令方向和峰值电流。实际转子角需要从测量辨识。支持诊断包的镜像也会保存五个电流采样孔和三相端电压各自的载波复相量。

也可使用 `--approach-sector` 选择同样的目标方向。此模式在目标前 90° 电角处缓升至 0.45 A，以 1.20 秒缓慢移动磁场至目标，再保持、缓降、关桥和采集。两个模式互斥。支持滑行记录的镜像把 0.40 秒关桥期间的三相端电压以 2 ms 分组保存，同时标记 ADC 贴轨。支持 `ENC` 的镜像会保存关桥时的 SPI 编码器原始响应和校验状态，三次读取均通过时才提供计数。

多个位置、相同频率和幅值的采集文件可用于估计固定在定子坐标下的偏差。取电感矩阵的两个量 `(Lαα−Lββ, 2Lαβ)`，理想转子旋转时它们画出圆，圆心给出固定偏差。用三个以上分布充分的位置拟合，并另留两份有独立转角参考的采集文件检验角差。返回的相对电角按 180° 取模，报告同时给出原始角、各组结果和分辨率。以下命令均为离线处理。

```powershell
python Tools/axis_bias_calibration.py circle pos0.json pos1.json pos2.json pos3.json --output calibration.json
python Tools/m3508_axis_probe.py --replay unknown.json --calibration calibration.json
python Tools/axis_bias_calibration.py compare calibration.json before.json after.json 90 --shaft rotor
```

新记录还可对同一时刻采到的 U−W 和 V−W 分别作差，并按实际采样时差对齐到载波中心。回放报告中的 `simultaneous_current_fit` 和原拟合使用同一份实测端电压。用这一路校准时，在 `circle` 或 `fit` 命令追加 `--current-method simultaneous`。模型会记住电流算法，这一路需要包含五孔原始相量的采集文件。

## M3508 绕组电阻与电感辨识

在 `V3_TEMP` 下构建独立的绕组辨识固件，默认串口镜像以 `-bench-winding-center-3508` 结尾。上电后等待命令。普通六步和一体化扫频镜像仍可用各自的构建开关生成。

```powershell
mingw32-make BOARD_R010=1 MOTOR_3508=1 CURRENT_SWEEP=1 CURRENT_PAIR=1 M3508_WINDING=1 release
python Tools/m3508_winding.py COM6
python Tools/m3508_winding.py COM6 --run --rotor-locked --output winding.json
python Tools/m3508_winding.py --replay winding.json
```

将 COM6 替换成板子实际枚举的 CH340 端口。带 `--run` 的命令用于转子已机械锁牢、限流供电的台架。测量共 17 段，约 7 秒，保留每相 1.5 A 保护、差分矢量 1 V 指令限幅和串口心跳。上位机将带 CRC 的分段回包保存到新文件。需要从板上重新导出时使用 `--read --output 新文件.json`，应在复位前读取。

母线诊断可单独运行 `python Tools/m3508_winding.py COM6 --bus-check --output bus_check.json`。此命令全程关桥。绕组固件 v2 在轮换三相端电压的采样位置时，每帧另外在原五次扫描的最后一个固定位置采母线，供控制和保护使用。对照测试先用原五次扫描取得基线，再按 32 个轮换位置分别统计固定点和移动点的母线原码，最后恢复原采样方式。每组保存最小、最大原码与总和。故障状态中，`SWP1` 保留最后处理的母线换算值，`ADC1` 有独立的故障快照与最新采样，`E00` 保留有源测量首次发生母线采样异常时的两笔原码和采样位置。上位机在故障导出时将这些记录一起保存。

前三段对三臂施加相同占空比，从 46% 到 54% 再回到 46%，检查 U、V、W 三路端电压相对母线的增益和返回误差。之后用 ±0.16 A、±0.32 A 测固定定子 α 方向的直流斜率，正反顺序各一次。在固定定子 α、β 两个方向以 0.30 A 峰值分别测约 154、301、521 Hz，采集两轴实际电流、两轴端电压。每段测量分别记录时间前后半窗、PWM 周期的奇偶采样位置；每个半窗覆盖全部 32 个位置。程序按实际 ADC 采样时序计算相量，按名义分压 RC 修正频响，通过两种激励合成二维阻抗矩阵。

输出的电阻对应板端到绕组的通路，电感对应当前锁轴角度下的两个定子方向。自检只校验相对于板载母线读数的端电压响应。输出的重复性与分辨率量级未计入 R010、放大器、线缆及分压器的绝对误差。采样幅值、正反向、独立采样位置或多个频点之间未达到质量要求时，上位机会给出拒绝原因。辨识程序保留原始记录，电机配置由操作者另行更新。

若专门测电感，可在上述构建命令中追加 `M3508_INDUCTANCE=1`。该固件（v3）在定子 α、β 两个方向分别施加 0.90 A 峰值的正弦电流给定，频率约为 301、521、1005 Hz。每相 1.5 A 保护和 1 V 电压指令限幅继续生效。上位机根据实测电流和端电压分别判断两轴电感；两轴均合格时，电感测量成功，电阻另列结果。使用 ST-LINK 时同时指定 `SWEEP_SWD=1`，并选择目录名含 `-winding-inductance-swd-center-3508` 的配套 ELF。

若专门测绕组电阻，在绕组构建命令中追加 `M3508_RESISTANCE=1`。使用 ST-LINK 时同时指定 `SWEEP_SWD=1`，选择目录名含 `-winding-resistance-v5-swd-center-3508` 的 ELF 并按下节操作。此固件（v5）一次启动约 4.5 秒。前三段自检端电压，随后沿定子 α 方向依次给定 `+0.45、−0.45、−0.90、+0.90、+0.90、−0.90、−0.45、+0.45 A`。每段等电流稳定后采样。前后对称的同一电流档取平均，再用正负 0.90 A 档的实测电压差除以实测电流差，消除固定零偏和随时间线性变化的零漂。

程序用 0.45 A 档、同极性两档之间的斜率、换向顺序和四组采样窗口交叉核对。正负大电流档的端电压差须达到 10 个 ADC 码（本板约 89 mV），分辨率与重复性量级须在估计值的 15% 以内。通过后报告电阻和误差量级，数据只够算初估时，显示已采到的正负平台给出的电阻和复核未通过的原因。得到的是测试温度下、从板端看进去的 α 方向等效相电阻，包含线缆和接头。

电阻专用固件 v5 直接使用 R010 板的 6 A 相电流停机阈值，最大电流给定仍为 0.90 A，电压指令限幅为 1 V。1.5 A 单笔读数不会中断电阻测量。上位机按版本读取此前采用 1.5 A 停机阈值的 v4 测量记录。

### 通过 ST-LINK 测量

仅接 ST-LINK 时，上位机可通过 SWD 读写台架固件的 RAM 信箱。用 64 位 Windows Python，并安装 STM32CubeProgrammer。以下命令从 `V3_TEMP` 执行，先构建带信箱的绕组辨识固件。

```powershell
mingw32-make BOARD_R010=1 MOTOR_3508=1 CURRENT_SWEEP=1 CURRENT_PAIR=1 M3508_WINDING=1 SWEEP_SWD=1 release
$elf = '.\build-v3-formal-pwm30000-ctrl20000-pair1-vscan5-scdefault-r010-sweep-bench-winding-swd-center-3508\STSPIN32G4.elf'
```

通过 STM32CubeProgrammer 烧录同目录下的 `STSPIN32G4.hex`，校验并让应用运行，然后断开编程器的软件会话，保持探头与板子相连。上位机使用配套 ELF 核对板上镜像。先读取状态、ADC 校准和关桥母线采样。

```powershell
python Tools/m3508_winding.py --stlink $elf
python Tools/current_sweep.py --stlink $elf --adc
python Tools/m3508_winding.py --stlink $elf --bus-check --output bus_check_20V.json
```

确认母线与电源设定相符、三相校准完成、功率桥已关断。机械夹具独立锁牢转子，双手离开并确认电源已限流后，启动一次测量。上位机仍需持续发送心跳。正常完成或保护中止后，状态中的 `flags & 2` 为零表示已关桥，此时可以松开夹具。

```powershell
python Tools/m3508_winding.py --stlink $elf --run --rotor-locked --output winding_20V.json
python Tools/m3508_winding.py --replay winding_20V.json
```

要测电流环带宽，将构建命令中的 `M3508_WINDING=1` 改为 `M3508_BENCH=1`，烧录新生成的 `-sweep-bench-swd-center-3508` 镜像。把 `$elf` 换成新镜像对应的 ELF，并在同样的锁轴、限流条件下运行 `python Tools/m3508_bench.py --stlink $elf --run --rotor-locked --csv current_loop_20V.csv`。

## COM6 软件复位与烧录交接

2026-12-03 在这块 STSPIN32G4 板上实测通过。保持板子供电，Type-C 接电脑，确认 CH340 在本机枚举为 **COM6**，**BOOT0 拨到 1**。一体化台架固件在功率桥关闭、扫频未运行时接受 `!RST` 加换行，随后调用 `NVIC_SystemReset()`。实测通过这一条串口命令进入 STM32 UART 下载模式，并完成写入、回读校验和启动。[复位命令实现](V3_TEMP/Application/system.c#L227)

### 1. 选定固件和准备工具

以下 PowerShell 从 `D:\resres\V3_TEMP` 执行。`$hex` 是已经实测使用的一体化测试镜像。烧录其他目标时，应把它指向本次任务明确指定的镜像。先确认台架处于待机或已关桥的故障状态。需要保留的扫频数据应在复位前用 `--read-bins` 导出。

```powershell
Set-Location -LiteralPath 'D:\resres\V3_TEMP' -ErrorAction Stop
$port = 'COM6'
$python = 'D:\Basstt_AI\Basstt_miniconda\python.exe'
$cube = 'C:\Program Files\STMicroelectronics\STM32Cube\STM32CubeProgrammer\bin\STM32_Programmer_CLI.exe'
$hex = 'D:\resres\V3_TEMP\build-v3-formal-pwm30000-ctrl20000-pair1-vscan5-scdefault-r010-sweep-bench-3508\STSPIN32G4.hex'
$env:PYTHONPATH = 'D:\控制原理\tmp\sine_bench_pydeps'
$env:PYTHONDONTWRITEBYTECODE = '1'
foreach ($path in $python, $cube, $hex) {
    if (!(Test-Path -LiteralPath $path -PathType Leaf)) { throw "Missing file: $path" }
}
```

### 2. 从应用发软件复位

应用串口速率为 **2,000,000 baud，8N1**。先查台架固件标识 `MBH1` 和状态 `SWP1`，确认关桥后再发 `!RST`。现有 `command()` 会按每字节约 4 ms 的间隔发送，适配固件轮询接收。复位后关闭串口，把 COM6 交给 CubeProgrammer。板子已在 STM32 下载模式时，直接执行第 3 步。

```powershell
@'
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path.cwd() / 'Tools'))
import serial
from current_sweep import query
from m3508_bench import read_profile
from m3508_winding import read_packet
from uart_jog import command

link = serial.Serial(port=None, baudrate=2000000, timeout=0, write_timeout=0.2)
link.port = sys.argv[1]
link.rts = False
link.dtr = False
with link:
    buffer = bytearray()
    try:
        read_profile(link, buffer)
    except RuntimeError:
        read_packet(link, buffer, 'CAP')
    state = query(link, buffer)
    if state.app not in (2, 5) or state.sweep == 1 or state.flags & 2:
        sys.exit('Reset refused: wait for idle or fault with the bridge off.')
    command(link, 'RST')
    time.sleep(0.22)
'@ | & $python - $port
if ($LASTEXITCODE -ne 0) { throw 'Application reset step failed.' }
```

### 3. 确认芯片，烧录并回读校验

下载模式使用 **115200 baud，8E1、无流控**。先用 `noinit=0` 握手。若 ROM 已经同步，则用 `noinit=1` 接续。只有探测成功且同时读到 **芯片 ID `0x468`** 和 **Flash 容量字 `0x1FFF75E0 : 0080`（128 KiB）**时，才写用户指定的镜像。`-v` 做回读校验，`-g 0x08000000` 启动新程序。烧录流程保持 Option Bytes 原值。

```powershell
$uart = @("port=$port", 'br=115200', 'P=EVEN', 'db=8', 'sb=1', 'fc=OFF')
$matched = $false
foreach ($mode in 0, 1) {
    $probe = (& $cube -c @uart "noinit=$mode" -r16 0x1FFF75E0 2 2>&1 | Out-String)
    $probeExit = $LASTEXITCODE
    Write-Output $probe
    if ($probeExit -eq 0 -and $probe -match 'Chip ID:\s*0x0?468\b' -and
        $probe -match '(?i)1FFF75E0\s*:\s*(?:0x)?0080\b') {
        $matched = $true
        break
    }
}
if (!$matched) { throw 'STM32 identity and Flash capacity were not confirmed. Flash skipped.' }

$log = (& $cube -c @uart noinit=1 -w $hex -v -g 0x08000000 2>&1 | Out-String)
$flashExit = $LASTEXITCODE
Write-Output $log
if ($flashExit -ne 0 -or $log -notmatch 'Download verified successfully' -or
    $log -notmatch 'Start operation achieved successfully') {
    throw 'Check the programmer log for download, verification and start status.'
}
```

### 4. 验证应用与处理失败

- 一体化镜像启动后等待约 650 ms，再运行 `& $python Tools\m3508_bench.py $port` 只读就绪状态。看三相原始采样可运行 `& $python Tools\uart_jog.py $port --adc`。校准通过的判据是 `state=2 fault=0 bridge_off=True` 和 `1024/1024`。新一轮扫频由用户明确启动，烧录验证到这里结束。
- `!RST` 只适用于包含该命令的一体化台架固件。普通三相扫频版、旧一体化镜像可能不认识它。`MBH1` 只确认协议版本，复位成功以第 3 步实际读到芯片 ID 为准。
- COM6 能打开只代表 CH340 已枚举。握手失败时，先确认端口空闲、板上供电和 BOOT0 位置，并区分应用回包和 ROM 回包。早期镜像或应用无回包时，可请操作者在 BOOT0=1 时触发一次板上 RST，并在电脑端等待下载握手。实板上的 RTS# 硬件复位先前没有得到握手验证。
- 若要让下一次普通上电直接进应用，烧录验证后把 BOOT0 拨回 0。继续做软件复位烧录时，保持 BOOT0=1，写完用 `-g` 启动应用。

## MN501 原板的 Type-C 单次试转

在 `V3_TEMP` 目录执行 `mingw32-make UART_JOG=1 release`。将目录名以 `-uart-jog` 结尾的构建产物烧录到板上。上电后电机等待命令。

安装 pyserial 的 Python 可用 `python Tools/uart_jog.py COM6` 读取状态和母线电压。追加 `--spin` 执行一次 I/f + HSO 试转，Iq 给定为 0.8 A，最长通电 1.2 秒。主机停止刷新给定 200 ms 后，固件关断 PWM。每次主控复位后最多接受一次试转。输出的转速是控制器估计值。

## 许可证

本仓库的新增原创贡献采用 **GNU General Public License version 2 only**（`GPL-2.0-only`）。同学提供的基线代码以原作者授权为准，原作者同意采用此协议的部分同样适用。[GPL v2 全文](LICENSE)

`V3_TEMP/Platform/CubeMX/` 和 `V3_TEMP/ThirdParty/hso_vendor/` 中的第三方组件沿用各自的版权声明和许可证。HSO 目录包含 ST Motor Control SDK 文件、预编译库和 Arm DSP 头文件。分发链接了这些组件的固件时，还需核对各组件的分发条件。[ST SLA0044 全文](LICENSES/SLA0044.txt) · [CubeMX 驱动及随附许可证](V3_TEMP/Platform/CubeMX/Drivers/)
