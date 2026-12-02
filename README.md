# STSPIN32G4 电机控制算法

本仓库以同学提供的 `V3_TEMP` 工程为起点，用于后续改进电机控制算法。首次提交保存了原始固件源码、构建依赖和配套控制框图，可用于对比后续改动。

- [电机控制代码](V3_TEMP/MotorControl/) 包含 FOC 电流环、速度控制、启动流程和转子位置观测器。
- [固件 Makefile](V3_TEMP/Makefile) 是构建入口。在 `V3_TEMP` 目录中使用 GNU Make 和 `arm-none-eabi` 工具链构建。
- [控制框图（PDF）](控制框图/V3_TEMP-控制框图.pdf) 与 [LaTeX 源文件](控制框图/V3_TEMP-控制框图.tex) 随工程保存。

## 许可证

本仓库的新增原创贡献采用 **GNU General Public License version 2 only**（`GPL-2.0-only`）。同学提供的基线代码以原作者授权为准，原作者同意采用此协议的部分同样适用。[GPL v2 全文](LICENSE)

`V3_TEMP/Platform/CubeMX/` 和 `V3_TEMP/ThirdParty/hso_vendor/` 中的第三方组件沿用各自的版权声明和许可证。HSO 目录包含 ST Motor Control SDK 文件、预编译库和 Arm DSP 头文件。分发链接了这些组件的固件时，还需核对各组件的分发条件。[ST SLA0044 全文](LICENSES/SLA0044.txt) · [CubeMX 驱动及随附许可证](V3_TEMP/Platform/CubeMX/Drivers/)
