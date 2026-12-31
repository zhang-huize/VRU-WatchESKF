# WatchESKF 1.1

Android 应用 ID 为 com.mobilewizards.watcheskf。

请先用浏览器打开 [使用说明](00_使用说明.html)，无需联网即可阅读。

| 任务 | 入口 |
|---|---|
| 构建、采集、导出、回放 | [使用说明](00_使用说明.html) |
| 导航结果、JNI、日志字段及桌面输入输出 | [接口文档](01_接口文档.html) |
| 算法模型与公式 | [算法说明 Word](WatchESKF1.1-算法说明.docx) |
| 在 Android 手表上运行 | [手表工程](01【手表程序源码】WatchESKF1.1/README.md) |
| 在 Windows 上运行滤波算法 | [桌面工程](02【滤波算法部分】WatchESKF1.1/README.md) |

两个工程独立运行。手表端支持按左右手保存个人参数，桌面端仅保留本次运行的标定结果。手表端导出的日志回放请用手表工程中的 replay_log.ps1 