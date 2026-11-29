# 主机健康与 SSH 断连监控

低占用后台脚本，开机自启，持续记录内存、网络与 SSH 会话状态，并在 SSH 断开时给出可读的归因标签，便于排查「SSH 老断」问题。

## 开机自启（当前状态）

本机已安装并启用 systemd 服务，**重启后会自动拉起**，无需手动启动：

```bash
systemctl is-enabled washbot-host-monitor   # 期望：enabled
systemctl is-active  washbot-host-monitor   # 期望：active
```

| 项 | 路径 / 说明 |
|----|-------------|
| 服务名 | `washbot-host-monitor.service` |
| 脚本 | `/home/sunrise/ros2_ws/scripts/host_health_monitor.sh` |
| 单元文件 | `/etc/systemd/system/washbot-host-monitor.service`（源：`deploy/systemd/`） |
| 日志 | `/var/log/washbot/host-monitor.log` |
| 资源限制 | `Nice=19`、`CPUQuota=5%`、空闲 IO；典型 RSS 约 3–4 MB |
| 采样周期 | 默认 30 秒；auth/OOM 事件约每 5 秒增量扫描 |

常用控制：

```bash
sudo systemctl status washbot-host-monitor
sudo systemctl restart washbot-host-monitor
sudo systemctl stop washbot-host-monitor      # 临时停
sudo systemctl disable washbot-host-monitor  # 取消开机自启（一般不需要）
```

## 安装（新机或重装）

在仓库根目录执行：

```bash
sudo bash /home/sunrise/ros2_ws/deploy/install_host_monitor.sh
```

会安装 unit、logrotate，并 `enable --now` 服务。

## 怎么看日志：SSH 为什么断

```bash
# 最近 SSH 相关事件
sudo grep 'component=ssh' /var/log/washbot/host-monitor.log | tail -40

# 只看异常断连（非用户主动退出）
sudo grep -E 'ssh_reason=abnormal_drop|ssh_reason=session_killed|likely_cause=oom|client_timeout' \
  /var/log/washbot/host-monitor.log

# 内存告警与 OOM
sudo grep -E 'component=oom|mem_crit|mem_warn|component=periodic' \
  /var/log/washbot/host-monitor.log | tail -30

# 实时跟踪
sudo tail -f /var/log/washbot/host-monitor.log
```

### `ssh_reason` 含义

| 标签 | 级别 | 含义 |
|------|------|------|
| `session_start` | INFO | 新 SSH 登录成功（含 IP/端口/认证方式） |
| `client_exit` | INFO | 客户端主动断开（`disconnected by user`） |
| `preauth_closed` | INFO | 认证完成前连接关闭 |
| `client_timeout` | WARN | 服务端判定客户端超时无响应 |
| `protocol_error` | WARN | 协议层异常 disconnect（非 code 11） |
| `abnormal_drop` | WARN | 有「Disconnected」但附近没有正常的 Received disconnect |
| `session_killed` | WARN | 会话被关闭，且附近没有对应的主动 disconnect（常见于重启、进程被杀、链路骤断、远端强杀） |

异常类（`abnormal_drop` / `session_killed` / `client_timeout`）同一行会附带快照，例如：

- `mem_avail_kb` / `mem_used_pct` / `swap_used_kb`
- `load1` / `load5`
- `operstate` / `ip` / `gw` / `gw_loss_pct`
- `ssh_established`
- `last_oom_age_s`（距上次 OOM 秒数；`-1` 表示本会话未见 OOM）
- 若断连发生在 OOM 后 60 秒内，会额外标 `likely_cause=oom`

### 日志行示例

```text
2026-08-27T11:42:48+08:00 INFO component=ssh event=session_start ssh_reason=session_start user=sunrise ip=10.10.32.40 port=33766 auth=password

2026-08-27T11:43:01+08:00 WARN component=ssh event=session_closed ssh_reason=session_killed user=sunrise mem_avail_kb=1599920 mem_used_pct=39 ... gw_loss_pct=0 ...

2026-08-27T11:36:27+08:00 WARN component=periodic event=snapshot notes=gw_loss ... gw_loss_pct=33.3333 ...
```

解读提示：

1. 多为 `client_exit` → 客户端自己关连接，主机侧正常。
2. `session_killed` 且 `gw_loss` / `operstate!=up` → 优先查 WiFi/网关。
3. `session_killed` 且 `mem_used_pct` 很高或 `likely_cause=oom` → 内存压力导致卡死或进程被杀。
4. 断连前后有 `component=boot` / 系统重启 → 主机重启或异常掉电。

## 周期监控项

正常时约每 10 个周期写一条 `DEBUG` 级快照；超阈值写 `WARN`/`CRIT`：

| 指标 | 阈值 |
|------|------|
| MemAvailable | &lt; 300MB → WARN；&lt; 150MB → CRIT |
| Load（1 分钟） | &gt; 6 → WARN |
| `wlan0` | 非 `up` → WARN |
| 默认网关 ping（3 包） | 有丢包 → WARN |

环境变量（可选，改 unit 的 `Environment=` 后 `daemon-reload` + `restart`）：

| 变量 | 默认 | 说明 |
|------|------|------|
| `INTERVAL_SEC` | `30` | 周期快照间隔（秒） |
| `IFACE` | `wlan0` | 监控的网卡名 |
| `LOG_FILE` | `/var/log/washbot/host-monitor.log` | 日志路径 |

## 日志轮转

`/etc/logrotate.d/washbot-host-monitor`：单文件约 10MB，保留 5 份并压缩。

## 相关主机加固（同次部署）

与监控配套、已在本机生效的项：

- **3GB Swap**：`/swapfile`，`vm.swappiness=10`
- **NTP**：`systemd-timesyncd` 已启用
- **journald**：最大约 256MB、保留 30 天
- **sshd**：`LogLevel VERBOSE`（`/etc/ssh/sshd_config.d/99-washbot-logging.conf`）

这些不替代监控脚本；排查 SSH 断连时仍以 `/var/log/washbot/host-monitor.log` 为主，辅以 `journalctl` / `dmesg`。

## 故障排查

```bash
# 服务起不来
sudo journalctl -u washbot-host-monitor -n 50 --no-pager

# 脚本语法
bash -n /home/sunrise/ros2_ws/scripts/host_health_monitor.sh

# 重新安装
sudo bash /home/sunrise/ros2_ws/deploy/install_host_monitor.sh
```

服务以 **root** 运行，只为只读 `auth.log` / `kern.log`；脚本不改系统配置。
