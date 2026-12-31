# WatchESKF 1.1 · 手表端源码与技术手册

解压后用 Android Studio 打开本目录。先读 [离线手册](docs/index.html)，或查看 [算法说明](docs/algorithm.md)、[接口与数据字典](docs/interfaces.md) 和 [个人标定](PERSONAL.md)。

## 构建 Android 应用

准备 JDK 17、Android SDK Platform 34、Build Tools 34.0.0 和 NDK 26.1.10909125。设置 JAVA_HOME 和 ANDROID_HOME，或在 Android Studio 中配置本地 SDK。首次构建需要下载 Gradle 8.2 和 Android Gradle Plugin 8.2.2 等依赖。Windows 建议使用较短的英文解压路径。

- Windows 运行 `.\gradlew.bat :watchlogger:assembleDebug`。
- macOS / Linux 运行 `sh gradlew :watchlogger:assembleDebug`。
- 输出为 `watchlogger/build/outputs/apk/debug/watchlogger-debug.apk`，支持 Android API 30 及以上 ARMv7 / ARM64 手表。应用 ID 为 com.mobilewizards.watcheskf，使用本机调试签名。更换应用 ID 后会独立安装，旧版日志请先从原应用导出，个人参数需重新标定。若与已安装版本签名不同，先备份记录，避免卸载造成数据丢失。

## 源码入口

| 目录 | 重点文件 |
|---|---|
| watchlogger/src/main/java/nav | Main 界面，Track 前台采集，FixClock 对时，Pipeline 排序与 10 Hz 处理，SessionLog 日志，Profile 个人档案 |
| watchlogger/src/main/jni | watch.cpp 为 JNI 入口，engine4.cpp 和 gi_engine.h 为 21 维滤波器，motion.h、stride.h、personal.h、launch.h、stop_gate.h、candidate.h 为运动前端 |
| watchlogger/src/main/jni/core | 坐标变换、惯性机械编排及公共数据类型 |
| tests | Java 回放、时间对照、设备基准及 C++ 单元测试源码 |

## 检查与回放

1. 在工程根目录执行 `python docs/check_example.py`，只需 Python 3 标准库。示例目录为 docs/example。
2. Windows x64 另安装 MinGW-w64 g++ 并加入 PATH，配置 64 位 JDK 17 的 JAVA_HOME。PowerShell 运行 `.\replay_log.ps1`，自动编译 Windows JNI 库和 Java 回放程序并运行合成样例。期望 frames=21，跨平台可能有微小浮点差。自有日志用 `.\replay_log.ps1 -Session <目录>`。
3. 从自己的调试版手表导出前先停止记录，运行 `adb devices -l` 和 `python export_logs.py --serial "<设备标识>"`。默认写入 outdoor 下。真实数据含位置和个人标定参数，请单独保护。

tests/Track.java 是独立设备基准入口，与 Replay.java 中的模拟 Track 同名，不能一次编译全部测试 Java 文件。tests/Replay.java 的历史数据评估依赖未随包提供的原始采集及手机匹配文件。tests/SyncTest.java 适用于原始时间同步实验记录。配套样例用于验证接口，不能据此评价精度。

## 范围与许可

本包提供 1.1 手表版工程及其测试源码。未包含历史桌面算法工程、实际轨迹、设备专用安装脚本、个人档案、local.properties、签名密钥、APK、预编译导航库及构建缓存。保留 Gradle Wrapper 启动 JAR。导出脚本改为显式指定设备，回放脚本改为从源码构建，不依赖原作者电脑路径。

保留原项目根目录 LICENSE 和 AUTHORS。原生部分另有 watchlogger/src/main/jni/LICENSE 和 core/LICENSE（GPL v3 文本）。Eigen 3.3.9 头文件随源码提供，保留文件内许可和版权声明。不同组件适用的条款请分别核对，根目录许可不能概括全部依赖。SHA256SUMS.txt 为包内文件校验清单。

---

项目开发　张惠泽 · 清华大学车辆与运载学院
