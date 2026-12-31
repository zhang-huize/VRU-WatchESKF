# WatchESKF 1.1 · 手表 IMU 与 GNSS 融合行人轨迹跟踪

WatchESKF 1.1 利用手表惯性测量单元（IMU）和全球导航卫星系统（GNSS）的观测，以 10 Hz 输出行人位置、速度、航向和运动状态。手机只用于离线评价。

行人匀速行走时，手腕仍会周期性地加速和减速。算法利用摆臂规律提取转向与步态信息，用卫星观测校正速度和位置，再由一个误差状态卡尔曼滤波器（ESKF）连续推算轨迹。

| 处理环节 | 主要计算 | 结果及用途 |
|---|---|---|
| 惯性数据 | 对齐三轴角速度与加速度，估计竖直方向和摆臂主轴。 | 分离转向运动，提取摆臂频率。 |
| 卫星观测 | 接收约 1 Hz 的位置和速度，利用历史位移标定步长。 | 构造一条前向速度观测，避免重复使用同一测速信息。 |
| 状态判断 | 联合判断手腕活动和近期卫星速度，识别静止与起步。 | 静止时约束零速，起步时恢复速度和位移。 |
| 轨迹融合 | 按航向变化传播水平速度和位置，融合卫星观测与运动约束。 | 以 0.1 秒为间隔输出轨迹及运动状态。 |

## 快速开始

在 **Windows x64** 上解压整个包，进入含有 `realtime.py` 的目录，在 PowerShell 中执行以下命令。需已安装 Python 3.10 或更新版本。包内已有 C++ 引擎，运行示例无需编译、手机数据或其他版本的工程。

```powershell
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
.\.venv\Scripts\python.exe realtime.py examples/walk --out output/demo.csv
Get-Content output/demo.csv -TotalCount 4
```

示例是 60 秒的合成数据，包含静止、行走和停车。正常运行时终端显示 `frames 600 late 0 raw WLS used 0`，输出文件含一行表头和 600 行轨迹。示例提供了定位速度，无需原始伪距率解算。合成数据用于检验接口和运行流程，不能用于评价定位精度。

**运行自检**  
以下测试比较目录回放和逐行输入的输出，并检查步长标定、异常窗口与历史失效。

```powershell
.\.venv\Scripts\python.exe -B -m unittest test_demo test_stride
```

## 接入手表数据

### 方式一　回放记录目录

将同一次连续采集的文件放入一个目录，严格使用下列文件名。可以按 [示例 IMU](examples/walk/watch_imu.csv) 和 [示例定位](examples/walk/watch_fix.csv) 的表头整理数据。CSV 使用 UTF-8 编码，按时间升序排列。

| 文件 | 用途 | 需要提供的内容 |
|---|---|---|
| `watch_imu.csv` | 必需 | `sensor,elapsedRealtimeNanos,x,y,z`。`ACC` 为含重力的加速度（m/s²），`GYR` 为角速度（rad/s）。三轴均为表体坐标。|
| `watch_fix.csv` | 必需 | `provider,elapsed_ns,unix_ms,lat_deg,lon_deg`。`provider` 使用 `GPS`，经纬度为度。建议同时提供 `alt_m,accuracy_m,speed_mps,bearing_deg,bearing_accuracy_deg`。|
| `watch_raw.ndjson` | 可选 | 逐行原始 GNSS 观测。缺少速度或有效方向时可配合星历补算。|
| `broadcast.nav` 或 `watch.nav` | 可选 | 与观测时段匹配的 RINEX 3 广播星历。优先读取前者，也可用 `--nav` 指定文件。|

```powershell
.\.venv\Scripts\python.exe realtime.py "D:\capture\walk01" --out output/walk01.csv
```

将示例路径换成自己的数据目录。`--out` 会覆盖同名输出文件。不同记录分别运行，标定历史不会跨进程继承。

- **时钟**　`elapsedRealtimeNanos` 和 `elapsed_ns` 使用同一台手表的开机单调时钟，单位均为纳秒。`unix_ms` 使用 Unix 时间戳，单位为毫秒。不要把两类时间戳互换。
- **传感器**　每类只接入一个数据源。未校准传感器名称含 `uncal` 时，程序会扣除 `biasX,biasY,biasZ`。静止时加速度模长应接近 9.81 m/s²。
- **卫星速度**　手表定位速度与多普勒速度共用一个观测通道。缺测可留空或填 `-1`，零值表示真实零速。只有原始观测而没有 GPS 位置时不能初始化。原始观测格式见 [live_inputs.py](model/live_inputs.py) 的 `raw` 函数。

### 方式二　实时逐行输入

以 `-` 作为数据源。每行输入一个 JSON 对象，程序逐帧向标准输出写入 JSON，诊断信息写入标准错误。以下命令用合成事件流模拟实时接入。

```powershell
Get-Content examples/stream.ndjson | .\.venv\Scripts\python.exe realtime.py - --reorder-ms 120 --out output/stream.csv
```

移除 `--out output/stream.csv` 即可直接读取逐行输出。上游保证有序时可用 `--reorder-ms 0`。下面三行仅展示格式，实际需持续发送事件。

```jsonl
{"sensor":"ACC","elapsedRealtimeNanos":0,"x":0,"y":0,"z":9.81}
{"sensor":"GYR","elapsedRealtimeNanos":0,"x":0,"y":0,"z":0}
{"provider":"GPS","elapsed_ns":0,"unix_ms":1700000000000,"lat_deg":0,"lon_deg":0,"accuracy_m":4,"speed_mps":0}
```

### 读取输出

| 字段 | 含义 |
|---|---|
| `t`, `utc` | 相对首个输出历元的秒数、Unix 时间戳（秒）。|
| `lat_deg`, `lon_deg` | 最终轨迹的纬度、经度（度）。|
| `speed_mps`, `heading_deg` | **对外使用的行人速度**（m/s，含起步预览）和航向（正北为零，顺时针为正，单位为度）。航向未确定时为空。|
| `state`, `turn` | 状态码见下文。`turn=1` 表示转弯。|
| `gnss_speed`, `speed_obs_mps` | 卫星原始速率和送入引擎的速率观测（m/s）。无有效测速时为空。|
| `speed_source` | `none` 无定位帧，`raw` 未修正或缺测速，`fallback` 经验先验，`distance` 使用个体步长。|
| `step_length_m`, `step_windows`, `personal_weight` | 帧末单步步长（m）、缓存的有效窗口数、当帧个体速度在步态先验中的权重。|
| `locked`, `beta_deg` | 当前摆臂参数是否锁定、方向偏差角（度）。未锁定时可能显示默认值 15°。|
| `compute_ms` | 处理开销（ms），不含完整的传输与缓冲延迟。|

`state` 取值为 `0` 行走或未定、`1` 静止候选、`2` 静止保持、`3` 静止保持期间有手腕活动、`4` 起步恢复。速度预览可能先于位置恢复。空值在 JSON 中为 `null`，在 CSV 中为空字段。

### 常见问题

| 现象 | 检查方法 |
|---|---|
| `No output` | 检查文件名、GPS 提供者及单调时钟。两路 IMU 齐备且最近定位在 0.5 秒内才能初始化。需要后续事件推动输出。|
| `IMU gap` 或 `Sensor time gap` | 任一 IMU 通道超过 0.35 秒未更新或事件时间出现大间断时，按连续片段拆分并重新启动。|
| `late` 持续增长 | 超出重排缓冲的迟到事件被丢弃。检查输入顺序，必要时增加标准输入的缓冲，允许范围为 0 至 1000 ms。|
| `step_length_m` 长期为空 | 检查连续直行时间、定位精度和摆臂规律。短距离、频繁转弯或异常摆臂可能无法完成标定。|

## 算法原理

以下公式使用 Markdown 数学语法，建议在支持 LaTeX 的阅读器中查看。

### 摆臂姿态标定与行人航向求解

#### 建立摆臂平面与人体前向的关系

对短时三轴角速度做主成分分析（PCA），将主特征向量作为摆臂平面法向量 $\mathbf n$。用陀螺仪传播竖直方向 $\mathbf k$，再用加速度参考校正。两者的叉积给出摆臂平面与水平面的交线方向 $\mathbf e$。

![摆臂平面与人体前向的关系](docs/assets/arm.png)

图 1　左图为垂直于交线的截面，右图为水平俯视图。人体前向与交线方向之间的有向夹角为 $\beta$。

$$
\mathbf e=\frac{\mathbf k\times\mathbf n}{\|\mathbf k\times\mathbf n\|},\quad \mathbf h=\mathbf e\times\mathbf k,\quad \mathbf f=\mathbf e\cos\beta+\mathbf h\sin\beta
$$

#### 用变摆长单摆描述肩肘运动

屈肘会改变手腕与等效旋转中心的距离。将肩、肘双摆等效为变杆长单摆，用 $L(\varphi)$ 表示随摆臂相位 $\varphi$ 变化的等效摆长，$\theta$ 表示相对零摆角方向 $\mathbf d$ 的摆角。手腕相对位置为

$$
\mathbf r=L(\varphi)(\mathbf e\sin\theta+\mathbf d\cos\theta)
$$

以同一只手完成一次往复为一个周期。左右迈步近似对称时，躯干前向运动每半周期重复。利用一次、三次谐波拟合摆角常数项和周期摆长，再从实测二次谐波中扣除预测的摆臂贡献。

为减小模型残差的影响，沿预测摆臂能量最小的相位方向投影，再合并多个窗口估计 $\beta$。主轴或姿态明显变化时暂停复用，并重新标定。

#### 分离摆臂角速度与人体转向

令 $c=\mathbf n^\top\mathbf k$，$\boldsymbol\omega$ 为手表角速度。将角速度沿摆臂主轴与竖直轴分解，按航向顺时针为正的约定，得到

$$
\omega_\psi\approx\frac{c\mathbf n^\top\boldsymbol\omega-\mathbf k^\top\boldsymbol\omega}{1-c^2}
$$

主轴不可用或过于接近竖直方向时，改用竖直投影。平滑后的转向角速度用于帧间传播，可靠的 GNSS 方向用于校正航向。标定的 $\beta$ 主要用于起步恢复。

### 个体步长标定与启停响应

#### 为什么需要步态速度先验

摆臂主频接近卫星测速采样频率时，周期摆动可能表现为缓慢的速度波动。例如，0.97 Hz 的摆动按 1 Hz 采样时，可能形成周期约 33 秒的干扰。算法用步态信息限制这类波动对行人速度的影响。

#### 从历史位移估计个体步长

将三轴角速度频谱的功率相加，在 0.7 至 1.3 Hz 范围内提取摆臂主频 $f_s$。正常行走时，一次同侧摆臂往复约对应两步。对相邻定位时刻的主频做梯形积分，得到累计步数 $S_i$。

$$
S_i=S_{i-1}+(f_{s,i-1}+f_{s,i})(t_i-t_{i-1})
$$

在近似直行的有效窗口内，用原始 GNSS 水平位置 $\mathbf p_i$ 对累计步数做线性回归。每步位移向量的模长给出单步步长。上横线表示窗口均值。

$$
\ell=\left\|\frac{\sum_i(S_i-\bar S)(\mathbf p_i-\bar{\mathbf p})}{\sum_i(S_i-\bar S)^2}\right\|
$$

窗口至少持续 14 秒并包含 10 个有效点。通过定位质量、频率稳定性和拟合残差检查后，取最近最多五个合格窗口的步长中位数 $\ell_m$。新标定结果从下一测速历元开始使用。

#### 将个体先验与卫星测速融合

初始参考速度 $v_0$ 由摆臂强度和频率的经验关系给出。个体权重 $\alpha$ 随有效窗口数量增加而提高，随步长离散程度增加而降低，直行时最高为 0.60，转弯时减半。

$$
v_g=(1-\alpha)v_0+\alpha(2f_s\ell_m)
$$

$$
z_v=\max\left(0,v_G+0.60\,\operatorname{clip}(v_g-v_G,-0.85,0.85)\right)
$$

第二式将速度差限制在 ±0.85 m/s，再以固定增益修正卫星速率 $v_G$。步态不可靠时保留原始测速。卫星测速缺失时不单独使用步态先验更新滤波器。

#### 静止保持与起步恢复

| 运动阶段 | 处理方式 |
|---|---|
| 静止保持 | 手腕安静与近期低速证据持续共存后施加零速约束，避免一次抬手引起轨迹漂移。 |
| 起步预览 | 检测到连续摆臂时估计候选速度。若当前主轴与历史轴一致，复用方向偏差角、摆角和摆长。 |
| 恢复行走 | 对候选速度积分估计起步位移。满足恢复条件后，将速度、位移和不确定度传给统一滤波器。 |

### 统一滤波与轨迹输出

#### 用航向变化传播水平轨迹

21 维误差状态由位置、速度、姿态小角以及陀螺仪和加速度计各自的零偏与比例因子误差组成。正常行走时，帧内假设速率不变，速度方向随航向旋转。

$$
\mathbf v_k^-=\mathbf R(\Delta\psi)\mathbf v_{k-1},\quad\mathbf p_k^-=\mathbf p_{k-1}+\mathbf A\mathbf v_{k-1}
$$

$$
\mathbf A=T\,\operatorname{sinc}(\Delta\psi/2)\,\mathbf R(\Delta\psi/2)
$$

其中 $T$ 为帧间隔，$\Delta\psi$ 为帧内航向变化量，$\mathbf R$ 为水平旋转矩阵。直行时位移等于速度乘时间，转弯时沿圆弧积分。正常行走不再将手腕推算的前向加速度输入滤波器。

#### 抑制左右波动，同时保留弯道形状

以人体前向 $\mathbf f$ 和右向 $\mathbf l$ 分解水平速度，将前向速度与修正后的卫星速率比较，将侧向速度约束在零附近。

$$
\mathbf z=\begin{bmatrix}\mathbf f^\top\mathbf v^- - z_v\\ \mathbf l^\top\mathbf v^-\end{bmatrix}
$$

直行时侧向观测标准差为 0.065 m/s，转弯时放宽到 0.24 m/s，减弱航向滞后对弯道的拉直作用。卫星位置修正沿前向和侧向分别限幅、逐步反馈，减少轨迹突跳。

## 源码与构建

| 路径 | 功能 |
|---|---|
| [realtime.py](realtime.py) | 事件接入、10 Hz 调度和引擎通信 |
| [model/arm_calibration.py](model/arm_calibration.py) · [rod_fit.py](model/rod_fit.py) | 姿态标定与等效摆长拟合 |
| [model/live_motion.py](model/live_motion.py) · [step_length.py](model/step_length.py) | 转向、步态识别与步长标定 |
| [model/startcheck](model/startcheck) | 起步恢复、ESKF 源码及 Windows x64 可执行文件 |
| [baseline](baseline) | 多普勒测速、静止门控和惯导基础代码 |

**可选重新编译**　准备支持 C++17 的 g++ 及 Eigen 头文件。将示例路径换成包含 `Eigen` 子目录的实际目录，关闭正在运行的引擎，再执行以下命令。

```powershell
$env:EIGEN3_INCLUDE_DIR = "D:\libs\eigen-3.3.9"
.\build.ps1
```

脚本在原位置生成 `model/startcheck/WatchESKF1.1.exe`。请配套使用本包内的 Python 和 C++ 引擎。

**适用范围**　面向正常摆臂步行。手表需提供定位信息，长时间失去 GNSS 时轨迹可能漂移。个体步长仅在本次会话中保存，仍有经验先验参与。跨受试者及跑步场景的表现尚未独立验证。

**代码来源**　滤波引擎包含基于武汉大学 i2Nav 团队 KF-GINS 修改的代码。源文件保留原版权声明，相关许可证见 [baseline/LICENSE](baseline/LICENSE) 和 [baseline/core/LICENSE](baseline/core/LICENSE)。

---

项目开发　张惠泽 · 清华大学车辆与运载学院
