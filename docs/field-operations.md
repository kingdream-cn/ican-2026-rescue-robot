# 实车现场部署与安全发车操作手册 (Field Operations SOP)

本手册汇总了无外网赛场环境下的网络连接、SSH 免密配置、安全发车预检、独立急停及常见异常排障流程。

---

## 1. 局域网与 SSH 免密准备

1. **同一热点接入**：操作电脑与车载 Raspberry Pi 4B 接入同一局域网热点（建议使用 5 GHz 手机热点以降低干扰）。
2. **配置免密公钥**（新电脑仅执行一次）：
   ```bash
   ssh-keygen -t ed25519
   ssh-copy-id ubuntu@<ROBOT_IP>
   ```
3. **按 MAC 自动寻车**：为避免每次热点重连 DHCP 分配新 IP，控制脚本支持按小车网卡 MAC 自动扫描当前局域网并缓存 IP：
   ```bash
   export ICAN_CAR_MAC="xx:xx:xx:xx:xx:xx"   # 替换为你的实车网卡 MAC
   bash scripts/host/car_control.sh auto check
   ```

---

## 2. 上电前四项安全强检（Pre-Flight Check）

| 检查项 | 达标标准 | 风险说明 |
| :--- | :--- | :--- |
| **底盘电池电压** | 车尾数显 **> 11.5 V** | 低于下限会导致麦轮动力衰减与锂电过放 |
| **发射电池电压** | 车尾数显 **> 7.5 V** | 电压偏低会导致弹丸初速不足、无法击倒靶牌 |
| **主控启动温度** | 系统强检 **< 70 °C**（冷机约 29–30 °C） | 超过 70 °C 发车门控自动拒绝启动 |
| **机械与起点摆位** | 四轮螺丝紧固、干爽水弹逐颗装填、四车角稳居起点框内 | 防止行驶掉轮、粘连卡弹及发车前 `inside_home=False` 拦截 |

---

## 3. 一键发车、收车与独立急停

### 发车（操作端）

```bash
# 射击版（默认：四点识别播报 + 入框单发击发 + 自动返航）
bash scripts/host/start_car.sh

# 无射击 50 分稳健保底版（四点识别播报 + 入框 + 自动返航，零发射）
bash scripts/host/start_50pt.sh
```

脚本自动完成 SHA-256 完整性校验、主控温度 `< 70 °C` 强检、相机 USB 防休眠唤醒及双引擎预热推理；终端出现 `inside_home=True` 与 `READY in wait_start` 后，输入小写 `go` 并回车发车。

### 独立急停（发车前务必在第二终端待命）

```bash
bash scripts/host/ssh_car.sh
# 提前输入以下命令但先不回车，遇异常立刻回车刹停：
bash ~/ros2_ws/src/ican_bringup/scripts/kill_hard.sh
```

### 收车与规范关机

```bash
bash scripts/host/stop_car.sh   # 等待出现 Clean complete 后再搬车或跑下一轮
# 关机前务必在车端执行：
sudo shutdown -h now            # 待断网后再关闭总电源开关，保护 TF 卡
```

---

## 4. 现场典型异常速查

| 现场现象 | 原因定位 | 快速处理方案 |
| :--- | :--- | :--- |
| 提示 `已有任务进程` | 上一轮节点未完全退出 | 先执行 `bash scripts/host/stop_car.sh`，待 `Clean complete` 后重试 |
| 提示 `inside_home=False` | 车体某个外角接近或压住起点框边线 | 将车体居中摆正（平行框线），确保四车角完全在框内 |
| 相机报 UVC `-110` 超时 | USB 供电波动或休眠挂起 | 执行收车后整车断电 5 秒重启（`run.sh` 会自动写 `power/control=on`） |
| 自动找 IP 未命中 | 电脑与小车不在同一网段或防火墙拦截 | 核对 `ICAN_CAR_MAC` 环境变量，或在热点连接列表中直接指定 IP |
| 运行中途 SSH 断线 | Wi-Fi 瞬时丢包 | 车端任务在后台继续离线运行；重连后可用 `car_control.sh auto log` 查看进度 |
