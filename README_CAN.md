# CAN 接口配置与电机测试

## 1. 激活环境并查看接口

在 Linux 上激活已安装 LeRobot 的 Conda 环境：

```bash
conda env list
conda activate lerobotv0.6
```

使用 `ip` 列出系统识别到的 CAN 接口：

```bash
ip -br link show type can
```

以下命令以 `can0` 到 `can3` 为例。请确认接口名称与实际输出一致，并确保当前用户可以使用 `sudo` 配置接口。

## 2. 配置 CAN FD 接口

按组配置接口。两组都使用 CAN FD，默认标称波特率为 1 Mbps，数据段波特率为 5 Mbps。工具会先关闭接口，再应用配置并重新启用。

```bash
lerobot-setup-can --mode=setup --interfaces=can0,can1 --use_fd=true
lerobot-setup-can --mode=setup --interfaces=can2,can3 --use_fd=true
```

查看各接口的详细信息，确认接口带有 `UP` 标志且波特率符合预期：

```bash
for iface in can0 can1 can2 can3; do
  ip -details link show dev "$iface"
done
```

## 3. 测试电机通信

确认接口已启用、电机已上电，再按组运行测试。测试会短暂使能电机，请先确保机械臂周围留有安全空间。

```bash
lerobot-setup-can --mode=test --interfaces=can0,can1 --use_fd=true
lerobot-setup-can --mode=test --interfaces=can2,can3 --use_fd=true
```

工具默认在每个接口上依次测试电机 ID `0x01` 到 `0x08`，发送使能指令、等待回传，再尝试发送失能指令。输出中的 `FOUND` 表示收到回传，`No response` 表示未收到回传。每次命令结束时，`Total motors found` 汇总本次检测到的电机数量。

## 4. 测量电机通信延迟

确认接口已启用、电机已上电后，运行 CAN FD 测速。测速期间会发送电机使能指令。

```bash
lerobot-setup-can --mode=speed --interfaces=can0,can1 --use_fd=true
```

工具在每个接口上选取第一个有回传的电机，默认发送 100 次测试请求。输出中的 `Success rate` 是收到回传的次数与总测试次数之比，`Avg latency` 是成功请求的平均往返延迟，`Max frequency` 是按平均延迟折算的频率。
