# VRU-WatchESKF

**考虑摆臂运动的腕戴式行人轨迹跟踪 · WatchESKF 1.1**

Pedestrian tracking for vulnerable road users (VRUs) using a smartwatch. A 21-state error-state Kalman filter combines wrist IMU and GNSS observations to estimate position, speed, heading and motion state at 10 Hz.

手腕随步态周期摆动，即使行人匀速前进，手表测得的速度也会起伏。WatchESKF 从惯性信号中分离摆臂与转向运动，用历史定位估计个体步长，再融合卫星观测，连续输出行人轨迹。在线运行只需手表数据。

[手表端算法](./03【手表程序源码】WatchESKF1.1/docs/algorithm.md) · [接口与数据字典](./03【手表程序源码】WatchESKF1.1/docs/interfaces.md) · [桌面端模型与公式](./02【滤波算法部分】WatchESKF1.1/README.md) · [完整推导（Word）](./04【算法说明】WatchESKF1.1.docx)

## 选择运行方式

| 目标 | 工程 | 入口 |
|---|---|---|
| 在 Android 手表上采集、定位、导出日志 | [手表程序源码](./03【手表程序源码】WatchESKF1.1/) | [构建与回放](./03【手表程序源码】WatchESKF1.1/README.md) · [个人标定](./03【手表程序源码】WatchESKF1.1/PERSONAL.md) |
| 在 Windows x64 上回放数据或接收实时事件 | [滤波算法](./02【滤波算法部分】WatchESKF1.1/) | [运行说明](./02【滤波算法部分】WatchESKF1.1/README.md) · [输入示例](./02【滤波算法部分】WatchESKF1.1/examples/walk/) |

两端可以独立运行。手表端按左右手分别保存个人参数，桌面端仅在当前会话中保存标定结果。**手表导出的日志应使用手表工程中的 `replay_log.ps1` 回放**，其字段与桌面端的原始输入不同。

下载完整目录后，用浏览器打开 [使用说明](./00_使用说明.html) 或 [接口文档](./01_接口文档.html) 即可离线查阅。GitHub 网页端可直接阅读上方 Markdown 文档。

## 快速开始

### 在电脑上运行一分钟合成示例

准备 Windows x64 和 Python 3.10 或更高版本。以下 PowerShell 命令从仓库根目录执行。工程包含预编译的 Windows 引擎及对应 C++ 源码。

```powershell
Set-Location -LiteralPath ".\02【滤波算法部分】WatchESKF1.1"
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
.\.venv\Scripts\python.exe realtime.py examples/walk --out output/demo.csv
Get-Content output/demo.csv -TotalCount 4
```

示例包含静止、行走和停车，预期输出 **600 帧**。使用 `python -B -m unittest test_demo test_stride` 可在已安装依赖的环境中检查回放、事件流和步长标定。合成数据只用于验证流程，不能作为定位精度依据。

### 在手表上运行

用 Android Studio 打开 [手表工程](./03【手表程序源码】WatchESKF1.1/)，配置 JDK 17、Android SDK 34 和 NDK 26.1.10909125。Windows 下若 Gradle 提示非 ASCII 路径，请将该工程复制到短英文路径。在工程根目录执行以下命令。

```powershell
python docs/check_example.py
.\gradlew.bat :watchlogger:assembleDebug
```

第一条命令检查 4 个示例日志的字段和时间对齐。第二条生成调试 APK。应用 ID 为 `com.mobilewizards.watcheskf`，支持 Android API 30 及以上 ARMv7 / ARM64 手表。安装后开启定位并授予精确定位权限。

## 算法流程

1. **摆臂标定**　通过主成分分析估计摆臂平面，利用谐波拟合摆角与等效摆长。姿态明显变化时重新标定。
2. **航向与测速**　分离手臂摆动和人体转向。根据稳定直行期间的位移与累计步数估计步长，按标定可靠性调整速度先验。
3. **起停恢复**　结合手腕活动与近期卫星测速判定静止。起步时复用可靠的历史姿态，估计候选速度与位移。
4. **统一滤波**　沿航向变化传播水平轨迹，直行时约束侧向速度，转弯时放宽约束以保留弯道形状。

![摆臂平面截面与人体前向俯视图](./02【滤波算法部分】WatchESKF1.1/docs/assets/arm.png)

左图展示摆臂平面法向量与竖直方向，右图中的 β 表示摆臂平面水平交线与人体前向之间的夹角。

## 结果接口

| 输出 | Android 的 Track.upload 行数组（从 0 开始） | 桌面 CSV / JSON |
|---|---|---|
| 时间 | 索引 0，UTC 毫秒 | `utc`，Unix 秒 |
| 纬度、经度 | 索引 1、2，度 | `lat_deg`、`lon_deg` |
| 航向 | 索引 3，正北起顺时针，度 | `heading_deg` |
| 行人速度 | 索引 4，m/s，含起步预览 | `speed_mps` |

手表端默认不上传数据。接入时只读取 `count` 行，异步使用前复制数据。定位缺失时轨迹可能漂移，短记录或频繁转弯可能无法完成个体步长标定。跨受试者泛化能力尚未独立验证。

## 代码来源与许可

工程包含基于武汉大学 i2Nav 团队 KF-GINS 修改的代码。各组件保留原作者与许可声明，请分别查阅[手表工程许可](./03【手表程序源码】WatchESKF1.1/LICENSE)、[手表原生组件许可](./03【手表程序源码】WatchESKF1.1/watchlogger/src/main/jni/LICENSE)和[桌面滤波组件许可](./02【滤波算法部分】WatchESKF1.1/baseline/LICENSE)。分享实测日志前请移除真实轨迹、时间、设备标识和个人标定信息。

---

项目开发　张惠泽 · 清华大学车辆与运载学院
