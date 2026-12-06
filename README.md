# AirPods 飞鼠

## 这是什么

戴着 AirPods 摇头晃脑，就能控制 Windows 上的鼠标光标。项目读取耳机的头部姿态，把朝向映射到屏幕坐标，并通过自适应滤波减少停住时的抖动。

主功能仅在支持头部跟踪的型号中可用，耳柄相关操作仅在 Airpods5 或支持相关操作的型号中可用。

支持两种连接方式。**Windows 蓝牙直连**由电脑直接读取耳机数据。如果你的电脑没有蓝牙或者蓝牙适配器，那么也可以用**iPhone 中继**由 AirPods Motion 采集姿态，再通过局域网发给电脑。

## 使用说明

以下命令在项目根目录用 PowerShell 7 运行。

### Windows 蓝牙直连

1. 准备支持的 USB 蓝牙适配器并启用 Secure Boot。从 [v0.3.4 下载 PodMotion 蓝牙后端 ZIP](https://github.com/Flechazo098/airpods-airmouse/releases/download/v0.3.4/PodMotion-Backend-Windows-x64.zip)，把 ZIP 内的文件直接解压到项目根目录下的 `build/windows-bluetooth/`。解压后，安装脚本的路径应为 `build/windows-bluetooth/Setup-PodMotionRadio.ps1`。
2. 从源码编译时，准备 Rust 1.87 或更新版、.NET 10 SDK 和任何一个支持 C++20 的 `g++`，然后运行：

   ```powershell
   cargo build --release --locked
   dotnet build .\adapters\windows-ui\AirPodsCalibration.csproj -c Release
   & .\adapters\windows-bluetooth\Build-Bluetooth.ps1
   ```

3. 用管理员 PowerShell 安装后端。安装脚本会检查签名的 USB/IP 依赖。若提示重启，重启后再运行安装命令，直到状态输出显示 `phase=ready`。

   ```powershell
   & .\adapters\windows-bluetooth\Setup-Bluetooth.ps1 -Action Install
   & .\adapters\windows-bluetooth\Setup-Bluetooth.ps1 -Action Status
   ```

4. 在 Windows 的「设置 → 蓝牙和设备」中配对并连接 AirPods，戴上两只耳机。用 PowerShell 启动校准窗口：

   ```powershell
   & .\adapters\windows-ui\Start-Calibration.ps1 -Direct -StemClicks
   ```

   `-StemClicks` 开启耳柄按压和滑动控制。电脑配对了多副 AirPods 时，可用 `-BluetoothAddress 'AA:BB:CC:DD:EE:FF'` 指定要连接的一副。

### iPhone 中继

1. 从 [GitHub Releases](https://github.com/Flechazo098/airpods-airmouse/releases/latest) 下载 AirPods Motion 的未签名 IPA，再通过 SideStore 等方式签名安装。也可使用 macOS 上的 Xcode 或仓库里的 **Build unsigned iOS IPA** 工作流自行构建。
2. 将 AirPods 连到 iPhone 并戴上。让 iPhone 与电脑连到同一局域网，确保电脑的 UDP `4245` 可从手机访问。准备一份文本密钥，使用至少 16 个无空格的 ASCII 可打印字符。可用下面的命令生成密钥并启动电脑端，将示例 IP 换成电脑实际的局域网 IP。

   ```powershell
   $keyFile = '.\build\ios\receiver-key.txt'
   New-Item -ItemType Directory -Path .\build\ios -Force | Out-Null
   if (-not (Test-Path -LiteralPath $keyFile)) {
       [Convert]::ToHexString([Security.Cryptography.RandomNumberGenerator]::GetBytes(24)) |
           Set-Content -LiteralPath $keyFile
   }
   & .\adapters\windows-ui\Start-Calibration.ps1 -Address '192.168.1.8' -KeyFile $keyFile
   ```

   首次使用中继时，如果尚无编译产物，先运行直连章节中的 `cargo build` 和 `dotnet build`。
3. **连接并开始采样。** 在 AirPods Motion 的「电脑接收端」填写电脑 IP 和同一份密钥。需要锁屏采样时，先打开「锁屏后继续采样」，再点「开始采样」，按提示允许「运动」和「本地网络」权限。

   <img src="docs/screenshots/ios-sampling.png" alt="iPhone 采样页面，顶部是开始采样，下方是电脑 IP 和连接密钥" width="260">

4. **开启耳柄操作。** 想用上下滑调灵敏度，在点「开始采样」前打开「用系统音量变化调灵敏度」。采样开始后，点「启用耳柄按压」，App 会用内置静音音轨接收单按和双按。也可以用页面底部的按钮操作鼠标。

   <img src="docs/screenshots/ios-controls.png" alt="iPhone 耳柄设置和左键、右键、头部滚动、灵敏度按钮" width="260">

### 校准和操作

跟随电脑弹窗中的 3D 示范，依次**平视 → 右转 → 回正 → 左转 → 回正 → 抬头 → 回正 → 低头 → 回正**。转头和抬低头各约 15–20°。每一步停住，等进度条完成再做下一步。校准后点击「启用飞鼠」或按 `Ctrl+Alt+F8`。

<img src="docs/screenshots/windows-calibration.png" alt="Windows 校准第 2 步，3D 头像演示右转，进度条提示保持姿势" width="464">

使用时，程序会从自然停头的动作中学习回摆幅度。至少积累三次有效停头后，它会用最近几次的中位数和离散程度抑制回摆。重新启动程序会重新学习。

需要按屏幕实际尺寸指向时，启动脚本加上 `-ScreenCm '60,33.8,70'`。三个数依次是主显示器可视宽度、高度和头部到面板的距离，单位为厘米。请换成自己的实测值，并在校准时正对屏幕中心。前倾或横移会影响指向，移动坐姿后可重新居中。

| 操作 | 功能 |
| --- | --- |
| 转头、抬头或低头 | 移动光标 |
| 单按 / 双按耳柄 | 左键 / 右键 |
| 上滑 / 下滑耳柄 | 提高 / 降低一档灵敏度，数值显示在电脑弹窗 |
| `Ctrl+Alt+F7` | 切换头部滚动，开启后抬头或低头滚动 |
| `Ctrl+Alt+F8` | 启用 / 暂停飞鼠 |
| `Ctrl+Alt+F9` | 暂停并重新设定中心 |
| `Ctrl+Alt+F10` | 退出接收端 |

耳柄滑动使用耳机发出的音量事件，音量也会跟着变。到达音量上限或下限时，同方向继续滑动可能不会产生新事件。

## 适用系统和型号

| 项目 | 当前支持与验证情况 |
| --- | --- |
| 电脑端 | **Windows 11 x64** 已实测，包含 3D 校准弹窗、鼠标控制、蓝牙直连和 iPhone 中继接收。 |
| iPhone 中继 | AirPods Motion 的最低构建目标为 **iOS 17**。实际使用还要求当前 iOS 版本能识别该耳机并提供头部运动数据。 |
| 已实测耳机 | **AirPods 5**，已验证 Windows 直连的姿态、单按、双按和上下滑动事件，以及 iPhone 中继的姿态和点击。耳柄滑动要求耳机本身支持滑动调音量。 |

其他型号可用性未知。

## 致谢

- Windows 蓝牙直连以 PodMotion 为参考并复用了部分后端代码。[PodMotion](https://github.com/BourbonJin/PodMotion)
- AirPods 协议分析和耳柄事件参考了 LibrePods 与 MousePods。[LibrePods](https://github.com/librepods-org/librepods) · [MousePods](https://github.com/starman-tech/Mousepods)
- 头部姿态防抖参考了 OpenTrack 的滤波实现。[OpenTrack](https://github.com/opentrack/opentrack)
- Windows 校准动画的头像改编自爱给网的 Human Base Head European。[模型来源](https://www.aigei.com/item/human_base_head_1.html)
