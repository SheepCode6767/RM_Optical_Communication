# RM_Optical_Communication

树莓派本地黑白灯光识别程序。程序使用 CSI 相机采集图像，在本机完成亮灭跟踪和协议解码，
通过 HTTP 提供网页预览、运行状态、参数设置和识别结果。

仓库地址：

```text
https://github.com/SheepCode6767/RM_Photo-Communication.git
```

## 1. 运行环境

建议使用以下环境：

- Raspberry Pi 4B 或 Raspberry Pi 5
- Raspberry Pi OS Bookworm，64 位
- 官方或质量可靠的 CSI 相机排线
- 足够功率的电源；相机高帧率运行时不要使用劣质充电器
- 已连接并能在画面中稳定显示的灯光发送装置

程序依赖以下系统软件包：

```text
python3-picamera2
python3-opencv
python3-numpy
```

这些包由安装脚本通过 `apt` 安装。不要优先使用
`pip install picamera2`，因为 Picamera2 需要与 Raspberry Pi OS 的相机组件配套。

## 2. 检查相机

先确认 CSI 相机能被系统识别。根据系统版本执行以下命令之一：

```bash
rpicam-hello --timeout 5000
```

旧版系统可能需要：

```bash
libcamera-hello --timeout 5000
```

能看到约 5 秒的相机预览，说明相机和排线基本正常。

如果相机不可用，先检查：

1. CSI 排线是否插到底、方向是否正确。
2. 使用的接口是否为树莓派对应的相机接口。
3. 是否正在运行其他占用相机的程序。
4. 树莓派是否因供电不足而出现相机初始化失败。

## 3. 从 Git 安装

先安装 Git：

```bash
sudo apt update
sudo apt install -y git
```

把程序放到用户主目录：

```bash
cd ~
git clone https://github.com/SheepCode6767/RM_Photo-Communication.git
cd RM_Photo-Communication
```

执行安装：

```bash
sudo bash install_pi_camera_stream.sh
```

安装脚本会：

1. 检查 `Picamera2`、OpenCV 和 NumPy。
2. 缺少依赖时自动通过 `apt` 安装。
3. 将程序安装到 `/opt/pi-camera-recognizer`。
4. 创建并启用 `pi-camera-recognizer.service`。
5. 设置树莓派开机自动启动识别服务。

必须使用 `sudo bash install_pi_camera_stream.sh`，不要使用 `sudo -i` 后再运行，
否则脚本可能无法正确识别服务运行用户。

## 4. 检查服务

查看服务状态：

```bash
sudo systemctl status pi-camera-recognizer
```

正常运行时应看到：

```text
Active: active (running)
```

查看实时日志：

```bash
journalctl -u pi-camera-recognizer -f
```

常用服务命令：

```bash
sudo systemctl restart pi-camera-recognizer
sudo systemctl stop pi-camera-recognizer
sudo systemctl start pi-camera-recognizer
sudo systemctl enable pi-camera-recognizer
```

## 5. 验证 HTTP 服务

在树莓派本机执行：

```bash
curl -fsS http://127.0.0.1:5000/status
curl -fsS http://127.0.0.1:5000/settings
curl -fsS http://127.0.0.1:5000/result
```

能返回 JSON 表示服务已启动。

查看树莓派当前 IP：

```bash
hostname -I
```

在其他电脑浏览器中打开：

```text
http://<树莓派实际IP>:5000
```

不要假设每台树莓派都是 `192.168.1.120`。如果使用网线直连，需要保证电脑和树莓派
位于同一网段，例如：

```text
电脑：192.168.1.100/24
树莓派：192.168.1.120/24
```

常用接口：

| 接口 | 用途 |
| --- | --- |
| `/` | 网页调试和实时图像 |
| `/video` | MJPEG 图像流 |
| `/status` | 帧率、协议、测试进度和警告 |
| `/settings` | 读取或修改参数 |
| `/result` | 最近一次识别结果 |
| `/api/events?after=序号` | 按序号读取新事件 |
| `/continue` | 单次模式继续或重新开始测试 |
| `/diagnostics` | 当前诊断信息 |

## 6. 设置协议和参数

参数不需要修改源码。推荐通过网页或 HTTP 接口设置。

例如切换为 V5：

```bash
curl -X POST http://127.0.0.1:5000/settings \
  -H "Content-Type: application/json" \
  -d '{"protocol_mode":"v5"}'
```

设置 V5 持续测试 100 次，并关闭网页图像流：

```bash
curl -X POST http://127.0.0.1:5000/settings \
  -H "Content-Type: application/json" \
  -d '{"protocol_mode":"v5","recognition_mode":"continuous","test_repetitions":100,"stream_enabled":false}'
```

设置会保存在运行服务的用户目录：

```text
~/.config/pi-camera-recognizer/settings.json
```

重复安装程序不会主动删除该文件，因此每台树莓派可以保留自己的曝光、阈值和测试配置。

主要参数：

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `camera_fps` | `120` | 相机目标帧率，只接受 120 |
| `exposure_us` | `4000` | 曝光时间，单位微秒 |
| `analogue_gain` | `1.5` | 模拟增益 |
| `brightness_threshold` | `180` | 开灯亮度阈值 |
| `off_brightness_threshold` | `145` | 灭灯亮度阈值，必须低于开灯阈值 |
| `min_area` | `4` | 最小亮区面积 |
| `frame_gap_ms` | `120` | 帧间灭灯判定时间 |
| `stream_enabled` | `true` | 是否开启网页图像流 |
| `stream_fps` | `15` | 网页预览帧率，不影响本地识别帧率 |
| `protocol_mode` | `v4b` | 可设为 `v3`、`v4b` 或 `v5` |
| `recognition_mode` | `normal` | 可设为 `normal`、`single` 或 `continuous` |
| `test_repetitions` | `100` | 持续测试目标次数 |

修改参数后通过 `/status` 检查是否已生效。

## 7. 更新程序

更新前建议确认当前程序可以运行。进入仓库目录：

```bash
cd ~/RM_Photo-Communication
```

拉取新版本并重新安装：

```bash
git pull --ff-only
sudo bash install_pi_camera_stream.sh
sudo systemctl restart pi-camera-recognizer
```

如果安装脚本运行前服务已经在运行，必须额外执行最后一条
`systemctl restart`，否则进程可能仍在使用启动前的 Python 文件。

更新后依次检查：

```bash
sudo systemctl status pi-camera-recognizer
curl -fsS http://127.0.0.1:5000/status
```

## 8. 私有仓库安装

如果 GitHub 仓库是 Private，直接使用 HTTPS 克隆会要求认证。
推荐为树莓派创建 GitHub Deploy Key，并只授予该仓库的只读权限。

在树莓派生成密钥：

```bash
ssh-keygen -t ed25519 -C "rm-photo-communication-rpi"
cat ~/.ssh/id_ed25519.pub
```

把输出的公钥添加到：

```text
GitHub 仓库 -> Settings -> Deploy keys -> Add deploy key
```

不要勾选写权限，然后使用 SSH 地址克隆：

```bash
git clone git@github.com:SheepCode6767/RM_Photo-Communication.git
```

不要将私钥、GitHub Token 或 WiFi 密码提交到仓库。

## 9. 常见问题

### 安装时提示缺少 Picamera2

执行：

```bash
sudo apt update
sudo apt install -y python3-picamera2 python3-opencv python3-numpy
```

然后重新运行安装脚本。

### 服务一直重启

查看日志：

```bash
journalctl -u pi-camera-recognizer -n 100 --no-pager
```

重点检查相机是否被占用、CSI 排线是否正常、Picamera2 是否安装完整。

如果日志提示相机权限问题，把运行服务的用户加入 `video` 组：

```bash
sudo usermod -aG video "$USER"
sudo reboot
```

### 网页无法连接

依次检查：

```bash
sudo systemctl status pi-camera-recognizer
hostname -I
curl -fsS http://127.0.0.1:5000/status
```

如果本机 `curl` 正常但其他电脑无法访问，检查两台设备是否在同一网段，
以及树莓派防火墙是否阻止了 TCP 5000 端口。

### 页面有画面但识别帧率低

先把网页参数 `stream_enabled` 设置为 `false`，然后查看 `/status` 中的
`recognizer_fps`。网页预览会占用 JPEG 编码和网络资源；关闭预览后识别仍会继续。

同时检查树莓派温度：

```bash
cat /sys/class/thermal/thermal_zone0/temp
```

结果除以 1000 就是摄氏度。

### 升级后行为没有变化

强制重启服务：

```bash
sudo systemctl restart pi-camera-recognizer
```

仍无变化时确认服务实际运行的文件：

```bash
systemctl cat pi-camera-recognizer
sed -n '1,20p' /opt/pi-camera-recognizer/pi_camera_recognizer_stream.py
```

## 10. 重新安装注意事项

重新运行安装脚本会覆盖：

```text
/opt/pi-camera-recognizer/pi_camera_recognizer_stream.py
```

它不会主动覆盖用户目录下的 `settings.json`。如果必须恢复到默认参数，
可以先停止服务并备份配置文件：

```bash
sudo systemctl stop pi-camera-recognizer
cp ~/.config/pi-camera-recognizer/settings.json \
   ~/.config/pi-camera-recognizer/settings.json.bak
```

不要在未备份的情况下删除配置文件。

## 11. 安全说明

HTTP 接口没有登录认证，默认监听所有网卡。该程序只应在可信的机器人局域网中运行，
不要直接映射到公网，也不要在公共网络中长期开放 5000 端口。
