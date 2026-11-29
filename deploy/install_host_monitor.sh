#!/usr/bin/env bash
# Install WashBot host health monitor (systemd + logrotate).
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
SCRIPT="$ROOT/scripts/host_health_monitor.sh"
UNIT_SRC="$ROOT/deploy/systemd/washbot-host-monitor.service"
LOGROTATE_SRC="$ROOT/deploy/logrotate/washbot-host-monitor"

if [ "$(id -u)" -ne 0 ]; then
  echo "Run as root: sudo bash $0" >&2
  exit 1
fi

if [ ! -x "$SCRIPT" ]; then
  chmod +x "$SCRIPT"
fi
if [ ! -f "$SCRIPT" ]; then
  echo "Missing $SCRIPT" >&2
  exit 1
fi

install -m 0644 "$UNIT_SRC" /etc/systemd/system/washbot-host-monitor.service
install -m 0644 "$LOGROTATE_SRC" /etc/logrotate.d/washbot-host-monitor
mkdir -p /var/log/washbot

systemctl daemon-reload
systemctl enable --now washbot-host-monitor.service
systemctl --no-pager --full status washbot-host-monitor.service || true
echo "Installed. Log: /var/log/washbot/host-monitor.log"
