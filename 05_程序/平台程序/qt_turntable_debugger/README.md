# 稳定平台调试上位机

直接打开 [Release/TurntableDebugger.exe](Release/TurntableDebugger.exe)。在本目录用 PowerShell 执行 `./build.ps1 -Package`，即可更新这个固定路径下的上位机。

同级目录 `H743_baseApp` 的已编译 HEX 会打包到 `Release/firmware`。只更新上位机时可加 `-SkipFirmware`。加 `-RunTests` 可运行协议、界面和主机模拟测试。Qt 与 MinGW 路径可通过脚本参数配置。

在「采样记录」选择「惯导与稳台响应」，准备采样后可以冻结并导出 CSV。主板保存最近 2.048 秒、每个控制拍一行的记录。导出需先让两轴退出闭环。用 CSV 中的 `ins_sequence` 识别实际惯导帧，重复序号只计一次，序号缺口处无法确认连续帧是否达标。
