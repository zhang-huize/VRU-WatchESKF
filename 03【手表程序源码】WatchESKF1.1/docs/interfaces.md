# 手表端接口与数据字典

**WatchESKF 1.1 · versionCode 9**　适用于接入、离线回放及联合测试。以下是应用内部接口。尚未提供独立 SDK、网络服务或云端协议。

## 01　按任务选择接口

| 目的 | 使用位置 | 需要注意 |
|---|---|---|
| 获取结果供显示或上报 | Track.upload(rows, count) | 同步空函数，必须自行实现消费端 |
| 比较轨迹和速度 | navigation.csv | 经纬度为度，heading_deg 可缺测 |
| 检查观测时序 | gnss.csv、imu.csv、performance.csv | 用开机时间对齐，区分原始与修正时刻 |
| 复现某次解算 | imu.csv + navigation.csv | 使用每段首帧参数和实际送入的观测 |
| 接入原生滤波器 | nav.Track.step(double[]) | 单会话、串行、就地覆盖，建议固定 32 元素 |

工程入口为 watchlogger/src/main。Java 代码位于 java/nav，C++ 位于 jni。应用 ID 为 com.mobilewizards.watcheskf。新旧应用 ID 不同，旧版记录与个人标定不会自动迁移。构建使用 JDK 17、Android SDK 34、NDK 26.1.10909125，最低 API 30，支持 armeabi-v7a 与 arm64-v8a。项目根目录执行以下命令生成调试包。

```powershell
.\gradlew.bat :watchlogger:assembleDebug
```

程序由 Main 启停，通过 Track 前台定位服务和工作线程采集。需要精确定位和系统定位开关。可选后台定位由用户在系统中选择。仅在停止状态切换左右手或清除标定。正常停止会排空排序队列、交接余批、刷盘并保存个人参数。强行结束进程或断电可能丢失尚未写入的数据。

## 02　输入约定

| 输入 | 字段及单位 | 行为 |
|---|---|---|
| 加速度 | TYPE_ACCELEROMETER，x/y/z，m/s² | 含重力，直接使用设备轴，不自行扣除重力 |
| 角速度 | TYPE_GYROSCOPE，x/y/z，rad/s | 右手系，顺序与加速度轴一致 |
| 定位 | GPS_PROVIDER，纬度、经度为度，高度 m | 高度缺失用 0，水平精度缺失用 20 m，下限 2 m |
| 速度 | Location.speed，m/s | [0,5] 有效，缺失或异常送 −1 |
| 方向 | Location.bearing，度 | 北起顺时针，0° 北、90° 东。无方向或已知方向精度 ≥90° 时先置 NaN |
| 时间 | elapsedRealtimeNanos 和 IMU timestamp | 开机单调纳秒；日志 utc_ms 为 Unix 毫秒 |

手表传感器采用设备原生轴，正常屏幕方向下 x 朝右、y 朝上、z 垂直屏幕向外。没有把左右手数据自动镜像。经纬度沿用系统 GPS 所给大地坐标，未进行地图坐标转换。输入高度沿用 Location 高度，不作为批次输出。

IMU 请求周期 20,000 μs，允许硬件批处理 80,000 μs；定位请求间隔 1,000 ms。实际频率取决于设备。100 ms 窗口内各传感器分别求均值，时间范围为左开右闭。不要把积分增量再次作为均值传入。

## 03　结果批次

```java
private void upload(double[][] rows, int count) { }
```

由 Track.report 同步调用。当前实现不发送数据，不要求服务器地址。正常每批 10 行，重置和停止时可能仅 1–9 行。只读取 0 至 count−1 行。行数组会被下批覆盖，异步操作必须在返回前复制。不要在导航线程阻塞等待网络。

| 下标 | 含义 | 单位与缺测 |
|---|---|---|
| 0 | 会话 UTC 时间戳 | ms，传输时可转 64 位整数 |
| 1 | 纬度 | ° |
| 2 | 经度 | ° |
| 3 | 行人运动航向 | [0,360)° 或 NaN |
| 4 | 水平速率或起步预览 | m/s |
| 5 | 当前历元距最近一次已接受定位的时长 | ms，不等于回调延迟和发送延迟 |

以下为建议的单行 JSON 表达，供讨论。字段命名和传输协议尚未在应用中实现。JSON 中用 null 表示未知角度，不要把 NaN 写成 0°。

```json
{"utc_ms":1700000000000,"lat_deg":30.0,"lon_deg":110.0,"heading_deg":null,"speed_mps":0.0,"fix_age_ms":0.0}
```

## 04　JNI 单帧协议

```java
static native boolean step(double[] d);
```

对应 libeskf.so 的 Java_nav_Track_step，成功返回 true，结果写回同一数组。原生端具有全局会话与共享变量，一次仅处理一条轨迹。调用方负责参数校验、时间顺序和异常恢复。每段必须以 d[0] = 0 且有定位的首帧开始。新段重建引擎。禁止以非首帧调用尚未初始化的会话。

### 调用前

| 下标 | 内容 | 单位或约定 |
|---|---|---|
| 0 | 段内相对时间 | s，frame × 0.1，首帧为 0 |
| 1–3 | gx、gy、gz | rad/s，先角速度 |
| 4–6 | ax、ay、az | m/s²，后加速度 |
| 7 | 本帧有新定位 | 1 或 0；0 时不能重复更新上一条速度 |
| 8–10 | 纬度、经度、高度 | rad、rad、m |
| 11 | 水平位置标准差输入 | m |
| 12 | 系统 GNSS 速度 | m/s，−1 缺测 |
| 13 | 采用的运动方向 | rad，可为 NaN，可能来自相邻定位差分 |
| 14–16 | 初始化加速度均值 | m/s²，仅首帧使用，最多 15 样本 |
| 17 | 定位对齐后的开机时间 | s，取 fix_elapsed_ns × 10⁻⁹，新定位时使用 |
| 18–22 | 输出保留 | 首次可置零 |
| 23–31 | 个人参数 | 段首读入，首次使用全零，每帧写回 |

### 返回后

| 下标 | 含义 |
|---|---|
| 0、1 | 纬度、经度，单位为度 |
| 2、3、4 | 航向度数、速度 m/s、状态码 |
| 18、19 | 本段有效步长 m 或 NaN、当前窗口数 0–5 |
| 20、21、22 | 速度来源码、个人步长权重、前端速度观测 m/s 或 NaN |
| 23、24、25 | 历史步长 m、有效窗口计数、对应摆臂频率 Hz |
| 26、27、28、29 | 设备系摆臂轴 x/y/z 单位向量及轴窗口计数 |
| 30、31 | 估计偏角 β（度）及其窗口计数 |

个人计数均以 20 为上限，表示学习支持程度。计数为零时对应的初始数值不应解释为有效标定。输入 0–4 已被覆盖，下一帧重新填入全部必要输入。若需保存 IMU，请在调用前复制。长度小于 23 返回 false，23–31 按旧版 23 元素模式运行，32 及以上启用个人参数。调用失败时应用停止会话，不能继续消费本帧。

下面的片段在原工程 nav 包内运行，展示静止首帧。此处经纬度为合成数据。

```java
double[] d = new double[32];
d[6] = d[16] = 9.81;
d[7] = 1;
d[8] = Math.toRadians(30);
d[9] = Math.toRadians(110);
d[10] = 10;
d[11] = 4;
d[12] = 0;
d[13] = Double.NaN;
d[17] = 10;
if (!Track.step(d)) throw new IllegalStateException("ESKF");
```

## 05　枚举与缺测约定

| state | 解释 | 读取建议 |
|---|---|---|
| 0 | 正常运动或初始未确定 | 不保证已建立航向 |
| 1 | 减速待停 | 静止约束尚未锁定 |
| 2 | 静止锁定，手腕平稳 | 启用水平零速约束 |
| 3 | 静止锁定，手腕活动或安静条件未满足 | 可能显示起步预览 |
| 4 | 释放或近期重新起步 | 过渡状态 |

| d[20] | speed_source | 解释 |
|---|---|---|
| 0 | none | 当前帧无新定位 |
| 1 | raw | 未使用步态先验，速度可能缺失 |
| 2 | fallback | 通用步态先验 |
| 3 | distance | 本段直行距离估计步长参与修正 |
| 4 | history | 跨次保存的步长参与修正 |

speed_source 记录前端计算路径，不能证明滤波器最终采纳了该观测。是否缺速须结合 used_speed_mps 和 speed_obs_mps 判断。heading_deg 缺测不代表静止。

## 06　四类 CSV 文件

目录为应用私有 files/outdoor/yyyyMMdd_HHmmss_SSS。UTF-8 编码，逗号分隔，首行字段名。每文件使用 32,768 字符缓冲，启动、约每 10 s 和正常停止时刷新。空字段表示该行不适用；NaN 表示数值未知。时间戳建议用 64 位整数读取。字段顺序以配套示例文件的表头为准。

### imu.csv · 10 Hz · 22 列

| 字段 | 定义 |
|---|---|
| elapsed_ns、utc_ms | 窗口历元开机纳秒、会话映射毫秒 |
| segment、frame | 分段号、段内帧号。−1 为等待定位期间的 IMU 行 |
| ax_mps2、ay_mps2、az_mps2 | 设备系加速度均值，m/s² |
| gx_radps、gy_radps、gz_radps | 设备系角速度均值，rad/s |
| init_ax、init_ay、init_az | 首帧初始化加速度，m/s² |
| prior_length、prior_steps、prior_hz | 段首历史步长 m、学习窗口计数、摆臂频率 Hz |
| axis_x、axis_y、axis_z、axis_windows | 段首摆臂轴和学习计数 |
| beta_deg、beta_windows | 段首偏角度数和学习计数 |

从 init_ax 起只在 frame=0 写入。该文件不能重建原始 50 Hz 波形。CSV 先加速度后角速度，JNI 顺序相反。

### navigation.csv · 10 Hz · 23 列

| 字段 | 定义 |
|---|---|
| elapsed_ns、utc_ms、segment、frame | 同 IMU；只记录已解算帧，帧号从 0 连续增加 |
| lat_deg、lon_deg、heading_deg、speed_mps | 纬度、经度、运动航向、水平速度 |
| state、compute_ms | 状态码、从窗口汇总到入批的墙钟耗时，不含排队、日志和界面 |
| fix_age_ms | 历元与最近接受定位的时间差，ms |
| fix_elapsed_ns | 仅新定位帧写入，对应 gnss.csv 的 aligned_ns |
| used_lat_rad、used_lon_rad、used_alt_m | 新定位帧的输入位置，弧度和米 |
| used_accuracy_m、used_speed_mps、used_bearing_rad | 处理后的精度、速率及方向，方向为弧度 |
| step_length_m、step_windows | 本段步长中位数和窗口数，不是历史档案 |
| speed_source、personal_weight、speed_obs_mps | 速度来源、先验权重、起停逻辑前的速度观测 |

### gnss.csv · 按系统回调 · 14 列

| 字段 | 定义 |
|---|---|
| elapsed_ns、utc_ms | 定位提供者给出的原始开机纳秒和原始 UTC 毫秒 |
| received_ns | 应用接收定位时的开机纳秒 |
| lat_deg、lon_deg、alt_m | 原始纬度、经度、高度 |
| speed_mps、bearing_deg | 原始水平速率和方向 |
| accuracy_m、vertical_accuracy_m | 水平与垂向精度，m |
| speed_accuracy_mps、bearing_accuracy_deg | 速度和方向精度，m/s、度 |
| aligned_ns | 修正后的开机纳秒，0 表示时间校验拒绝；非零也可能因迟到未被使用 |
| received_session_utc_ms | 接收时刻按会话起点换算的 Unix 毫秒 |

### performance.csv · 启停及约 10 秒一次 · 17 列

| 字段 | 定义 |
|---|---|
| elapsed_ns、utc_ms、runtime_ms | 采样时开机纳秒、系统当前墙钟毫秒、服务运行毫秒 |
| charge_uAh、current_uA、battery_pct、charging | 电荷计数、系统瞬时电流、电量百分比、充电标志 |
| worker_cpu_ms、frames | 工作线程累计 CPU 毫秒、累计解算帧数 |
| avg_ms、max_ms | 本次服务累计平均和最大单帧耗时 |
| late_events、resets | 迟到事件数、重置次数；迟到事件可能被接纳 |
| missed_epochs、over_100ms | 由间隔估算的缺失历元数、计算超过 100 ms 的帧数 |
| acc_arrival_ms、gyro_arrival_ms | 最近加速度和陀螺样本回调时差快照，初始可为零 |

Android 电池属性可能返回 −2147483648。遇到不支持、充电、单位异常或计数反向时，不用该段估算能耗。非充电时整机平均电流约为电荷减少量（μAh）× 3600 / 运行时间差（ms）。该数包含屏幕、GNSS、系统和无线连接，算法增量需同条件空闲对照。

## 07　导出、复现和验收

在手表工程根目录运行以下命令。Windows 回放脚本会从源码构建 JNI 库。先结束记录，等界面提示已保存。不要清除应用数据。

```powershell
adb devices -l
python export_logs.py --serial "<目标设备 ADB 标识>"
.\replay_log.ps1 ".\outdoor\<会话目录>"
```

回放跳过 frame=-1，按同一会话内的 (segment, frame) 关联 IMU 与导航，核对 elapsed_ns 和 utc_ms。首帧恢复个人参数，随后按 fix_elapsed_ns 和 used_* 重新送入滤波器。不要把全部原始 GNSS 回调重复送入。原工程也支持旧 13 列 IMU 和旧 18 列导航日志，缺失的个人参数不能从旧日志反推。

| 验收点 | 合成样例预期 |
|---|---|
| 来源 | 静止合成 IMU 和 3 条合成定位，非实测轨迹 |
| 行数 | IMU 21，导航 21，GNSS 3，性能 2，不计表头 |
| 时间 | 首帧 10,000,000,000 ns，末帧 12,000,000,000 ns，间隔 100 ms |
| 批次 | 10、10、1，最后一行由结束操作交接 |
| 回放 | 同一 Windows 构建严格比较 21 帧，差异帧数 0；跨平台允许浮点差异 |

示例性能文件的电池和线程 CPU 输入为占位值，compute_ms 来自电脑调用，不能用于推算手表功耗。样例只验收协议。包内 check_example.py 仅依赖 Python 标准库，运行后检查文件结构、时间和关联关系，不执行滤波器。

## 08　定位问题与分享边界

- 有 IMU 无导航时，先检查定位回调数量，再检查 aligned_ns、两路 IMU 时差及首次定位年龄。不要把等待定位行当成导航丢帧。
- 检查中断时按段统计相邻 elapsed_ns 差，同时查看 resets、迟到计数和定位年龄。规则的 100 ms 时间戳不能证明实时交付没有延迟。
- 定位原始 UTC、会话映射 UTC、系统墙钟三者来源不同。跨机评价先对时，航向误差采用最短圆周角差。
- 分享真实数据前移除轨迹、精确时间、设备标识和个人标定快照。应用内清除档案不会删除旧日志。工程包含带 GPL v3 许可文本的原生组件，分发源码或二进制前应另行核对各组件许可。

---

项目开发　张惠泽 · 清华大学车辆与运载学院
