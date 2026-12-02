# CAN 接口命令行操作流程

在 Linux 上先进入已安装 LeRobot 的环境，并确认系统已识别 `can0` 到 `can3`、有 `ip` 命令，并允许使用 `sudo` 配置接口。

## 配置 CAN 接口

按顺序执行这两条配置命令：

```bash
lerobot-setup-can --mode=setup --interfaces=can0,can1
lerobot-setup-can --mode=setup --interfaces=can2,can3 --use_fd=true
```

每组接口会先关闭，再配置并启用。第一条命令沿用工具的默认值 `use_fd=true`，所以两组都是 CAN FD，默认标称波特率为 1 Mbps，数据段波特率为 5 Mbps。

配置完成后，可查看各接口的 `UP` 标志和波特率：

```bash
for iface in can0 can1 can2 can3; do
  ip -details link show dev "$iface"
done
```

## 测试电机

确认接口已启用、电机已上电后，按组测试：

```bash
lerobot-setup-can --mode=test --interfaces=can0,can1
lerobot-setup-can --mode=test --interfaces=can2,can3 --use_fd=true
```

两条命令都使用 CAN FD。工具默认依次测试电机 ID `0x01` 到 `0x08`，向每个 ID 发送使能指令、等待 CAN 回传，再尝试发送失能指令。测试时电机会短暂使能。结束后可查看各接口的回传结果和 `Total motors found` 汇总。
