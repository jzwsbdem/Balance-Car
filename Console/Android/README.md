# Android Console

[项目主页](../../README.md) · [PC Console](../README.md)

Android Console 通过手机蓝牙直接连接 HC-08，横屏显示实时波形和 OLED 菜单。页面资源随 APK 打包，使用时无需启动电脑端服务。

![Android Console 横屏界面](../Miscellaneous/android-console.jpg)

## 构建与安装

- 手机需要 Android 8.0（API 26）或更高版本，并支持 BLE。
- 构建需要 JDK 17、Android SDK Platform 35 和 Build Tools 35.0.0。设置 `ANDROID_HOME`，或通过 Android Studio 生成 `local.properties`。
- 保留上级目录中的 [js](../js/) 和 [style.css](../style.css)。构建任务会复制协议、OLED、波形和遥控组件，并从桌面样式提取主题变量。

在仓库根目录打开 PowerShell，执行以下命令。

```powershell
cd Console/Android
.\gradlew.bat :app:packagePortable
```

将生成的 `dist/BalanceCarConsole-Portable.apk` 传到手机安装。该任务使用 debug 签名，适合本地测试。应用包名为 `sirius.jzwsbdem.balance`。

## 连接小车

1. 打开手机蓝牙，允许应用请求的权限。Android 12 及以上需要附近设备权限，较早版本扫描 BLE 需要定位权限。
2. 点击 **BLE CONNECT**，选择小车的 HC-08。等待 **DEVICE ONLINE** 后再操作。
3. 如果界面显示 **DATA STALE**，先检查蓝牙连接和小车供电。连接恢复后，打开 **SYSTEM** 并点击 **SYNC**。

## 波形与 OLED

左侧可切换 PITCH、SPEED、FILTER、POSITION、DUTY、YAW、RATE 和 LINE。**FREEZE** 暂停绘图，**CLR** 清空曲线。

右侧 OLED 菜单在手机本地绘制。**KEY1–KEY4** 将按键操作发给 STM32。若手机显示与车载屏幕不一致，先用 **VERIFY** 请求菜单快照并比较差异，再用 **ALIGN** 同步手机菜单。车载端正在编辑或显示弹窗时，先退出该状态再对齐。

## 底部操作面板

| 面板 | 用法 |
| --- | --- |
| **EDITOR** | 修改参数后用 **APPLY** 写入运行内存，核对回读值。停止运行后使用 **SAVE** 将已应用的参数保存到 Flash。 |
| **PAD** | 在小车进入模式 V 并平衡后控制油门、转向和喇叭。**CUT OUTPUT** 发送停止命令，电机停止输出后车身可能倒下。 |
| **SYSTEM** | 查看连接状态，执行 **SYNC**、**START**、**STOP** 和 **CALIBRATE**。校准时保持车身静止。 |

编辑器包含速度前馈、偏航角速度 PID、模式 II 和 III 各自的停车减速度，以及模式 III 的 Turn Lead。参数按当前模式的控制逻辑生效。批量自动调参和遥测 CSV 导出见 [PC Console](../README.md)。
