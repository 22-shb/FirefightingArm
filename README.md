# FirefightingArm — LID V23

我把工科赛机器人的任务一改成了一个独立的视觉取放任务。小车先找盖子，夹起后再找罐体，把盖子放到罐口。当前流程不跑图、不转圈，也不摇晃机械臂。

[从工科赛到自动盖罐口](docs/COMPETITION_ADAPTATION.md) · [第三方代码说明](THIRD_PARTY_NOTICES.md)
仓库包含 STM32 固件、MaixCAM2 脚本和主机测试。模型权重未随仓库发布，请自行将匹配的模型描述文件和配套权重放到相机上，再部署 Vision/main.py。

主控工程为 `Firmware/MDK-ARM/FirefightingArm.uvprojx`，手动烧录文件为 `Firmware/MDK-ARM/build/FirefightingArm.hex`。OLED 显示 `FIRE ARM LID V23`。MaixCAM2 使用 V21 的 `Vision/main.py` 和已有的板端模型 `/root/models/model_12249.mud`。

## 动作

1. 按原方式摆到物理零位并按 PA0。CH1 保持 35°，夹爪闭合，机械臂进入观察位。
2. 按盖子中心做原来的 Y 向粗对准，距画面底部 30 像素停靠。停车确认后 CH1 转至 70°，等待 500 ms 后张开夹爪。
3. 用盖子中心对准 `(400,82)`。五帧在容差内并确认四轮停稳后，下放到抓盖姿态。手动示教得到的 M2 −511.91°、M3 +764.48° 按原 PA0 零点的电机轴偏移使用，M1 沿用 +260°。
4. 夹紧并抬回观察姿态，重新接收罐体坐标。夹爪保持闭合，使用罐口准心 `(400,82)`，等新鲜的罐体帧和编码器确认停车。
5. 使用原任务一下放动作盖罐口，到位后松爪，抬到观察位再回 PA0 零位，CH1 回 35°。

堵转时，OLED 末行标出机械臂轴或车轮。`STALL` 表示电机反馈堵转，`PROTECT` 表示驱动器已进入堵转保护。

## 视觉串口

UART0 使用 115200 8N1，两板共地。

- MaixCAM2 U0T → STM32 PD2（UART5 RX），回传坐标。
- STM32 PC12（UART5 TX）→ MaixCAM2 U0R，发送目标切换指令。

主控进入盖子定位时发送 `SEL,LID\n`，确认夹盖并抬回观察位后发送 `SEL,BOX\n`。相机默认只跟踪盖子，每次只显示和发送当前类别，最多 20 帧/秒。每类取最高置信度检测框的中心。

- `L1,x,y\n` 为盖子，`B1,x,y\n` 为罐体。
- 当前类未识别时，该类发送 `-1,-1`。
- 主控只使用当前阶段的新鲜帧，缺少对应帧时停车并重试切换。OLED 显示 `WAIT CAM LID` 或 `WAIT CAM BOX`。收到当前类别的无目标帧则显示 `LID NOT SEEN` 或 `BOX NOT SEEN`。

模型导出的 ONNX 类别顺序为 `0=box, 1=lid`。板端脚本加载时也检查该顺序。原罐口对位按现有模型的罐体检测框中心执行。实际盖合、夹持和两种姿态的运动间隙待实车核对。

## 构建与验证

目标芯片为 STM32F407VGTx。Windows 下安装 GCC、Python 3、Keil µVision、ARMCC 5.06u7 和 STM32F4xx_DFP 3.1.1，在仓库根目录执行以下命令。

~~~
.\tools\test.ps1
.\tools\build.ps1
~~~

测试脚本支持 -Python 和 -Compiler 指定可执行文件。构建脚本支持 -KeilRoot 指定安装目录，只编译，不烧录。主机测试模拟了相机和部分硬件接口。首次联调请用无火空罐，先检查零位、夹爪行程及下放间隙。
