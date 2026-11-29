#!/usr/bin/env bash
# Low-overhead host health + SSH disconnect attribution monitor.
# Designed for ~2.5GiB embedded boards (RDK). Polls every INTERVAL_SEC.
set -u

INTERVAL_SEC="${INTERVAL_SEC:-30}"
IFACE="${IFACE:-wlan0}"
AUTH_LOG="${AUTH_LOG:-/var/log/auth.log}"
KERN_LOG="${KERN_LOG:-/var/log/kern.log}"
STATE_DIR="${STATE_DIR:-/run/washbot-host-monitor}"
LOG_FILE="${LOG_FILE:-/var/log/washbot/host-monitor.log}"

MEM_WARN_KB=$((300 * 1024))
MEM_CRIT_KB=$((150 * 1024))
LOAD_WARN=6
OOM_SSH_WINDOW_SEC=60

mkdir -p "$STATE_DIR"
mkdir -p "$(dirname "$LOG_FILE")"

AUTH_OFFSET_FILE="$STATE_DIR/auth.offset"
KERN_OFFSET_FILE="$STATE_DIR/kern.offset"
LAST_OOM_EPOCH_FILE="$STATE_DIR/last_oom.epoch"
# Track recent "Received disconnect" lines so lone "Disconnected from" / session closed can be classified.
RECENT_DISCONNECT_FILE="$STATE_DIR/recent_disconnects"
: >"$RECENT_DISCONNECT_FILE"

# Snapshot vars updated each loop (used by SSH attribution)
SNAP_MEM_AVAIL_KB=0
SNAP_MEM_USED_PCT=0
SNAP_SWAP_USED_KB=0
SNAP_LOAD1=0
SNAP_LOAD5=0
SNAP_IFACE_STATE=unknown
SNAP_IFACE_IP=
SNAP_GW=
SNAP_GW_LOSS=
SNAP_GW_RTT=
SNAP_SSH_COUNT=0

log_line() {
  local level="$1"
  shift
  local ts
  ts="$(date -Iseconds 2>/dev/null || date '+%Y-%m-%dT%H:%M:%S%z')"
  printf '%s %s %s\n' "$ts" "$level" "$*" >>"$LOG_FILE"
}

file_size() {
  local f="$1"
  if [ -r "$f" ]; then
    wc -c <"$f" | tr -d ' '
  else
    echo 0
  fi
}

read_offset() {
  local f="$1"
  if [ -f "$f" ]; then
    cat "$f"
  else
    echo 0
  fi
}

write_offset() {
  echo "$2" >"$1"
}

# Read new bytes from log since last offset; handle rotation/truncation.
read_new_bytes() {
  local path="$1"
  local offset_file="$2"
  local size offset
  size="$(file_size "$path")"
  offset="$(read_offset "$offset_file")"
  if [ "$size" -lt "$offset" ]; then
    offset=0
  fi
  if [ "$size" -le "$offset" ]; then
    write_offset "$offset_file" "$size"
    return 1
  fi
  # shellcheck disable=SC2002
  dd if="$path" bs=1 skip="$offset" count=$((size - offset)) 2>/dev/null || true
  write_offset "$offset_file" "$size"
  return 0
}

last_oom_age_s() {
  if [ -f "$LAST_OOM_EPOCH_FILE" ]; then
    local last now
    last="$(cat "$LAST_OOM_EPOCH_FILE")"
    now="$(date +%s)"
    echo $((now - last))
  else
    echo -1
  fi
}

update_snapshot() {
  local mem_total mem_avail mem_used swap_total swap_free swap_used
  mem_total="$(awk '/^MemTotal:/ {print $2}' /proc/meminfo)"
  mem_avail="$(awk '/^MemAvailable:/ {print $2}' /proc/meminfo)"
  mem_used=$((mem_total - mem_avail))
  SNAP_MEM_AVAIL_KB="$mem_avail"
  if [ "$mem_total" -gt 0 ]; then
    SNAP_MEM_USED_PCT=$((mem_used * 100 / mem_total))
  else
    SNAP_MEM_USED_PCT=0
  fi
  swap_total="$(awk '/^SwapTotal:/ {print $2}' /proc/meminfo)"
  swap_free="$(awk '/^SwapFree:/ {print $2}' /proc/meminfo)"
  swap_used=$((swap_total - swap_free))
  SNAP_SWAP_USED_KB="$swap_used"

  # loadavg: "1.23 0.45 0.12 ..."
  read -r SNAP_LOAD1 SNAP_LOAD5 _ </proc/loadavg

  if [ -r "/sys/class/net/$IFACE/operstate" ]; then
    SNAP_IFACE_STATE="$(cat "/sys/class/net/$IFACE/operstate")"
  else
    SNAP_IFACE_STATE=missing
  fi
  SNAP_IFACE_IP="$(ip -4 -o addr show dev "$IFACE" 2>/dev/null | awk '{print $4}' | head -1)"
  SNAP_IFACE_IP="${SNAP_IFACE_IP:-none}"

  SNAP_GW="$(ip route show default 2>/dev/null | awk '/default/ {print $3; exit}')"
  SNAP_GW="${SNAP_GW:-none}"
  SNAP_GW_LOSS=na
  SNAP_GW_RTT=na
  if [ "$SNAP_GW" != "none" ]; then
    # 3 packets, short timeout; parse packet loss %
    local ping_out
    ping_out="$(ping -c 3 -W 1 -n "$SNAP_GW" 2>/dev/null || true)"
    SNAP_GW_LOSS="$(printf '%s\n' "$ping_out" | awk -F',' '/packet loss/ {gsub(/[^0-9.]/,"",$3); print $3; exit}')"
    SNAP_GW_LOSS="${SNAP_GW_LOSS:-100}"
    SNAP_GW_RTT="$(printf '%s\n' "$ping_out" | awk -F'/' '/rtt|round-trip/ {print $5; exit}')"
    SNAP_GW_RTT="${SNAP_GW_RTT:-na}"
  fi

  # Established SSH on port 22 (ss is cheap)
  if command -v ss >/dev/null 2>&1; then
    SNAP_SSH_COUNT="$(ss -tn state established '( sport = :22 or dport = :22 )' 2>/dev/null | awk 'NR>1' | wc -l | tr -d ' ')"
  else
    SNAP_SSH_COUNT=0
  fi
}

snapshot_kv() {
  local oom_age
  oom_age="$(last_oom_age_s)"
  printf 'mem_avail_kb=%s mem_used_pct=%s swap_used_kb=%s load1=%s load5=%s iface=%s operstate=%s ip=%s gw=%s gw_loss_pct=%s gw_rtt_ms=%s ssh_established=%s last_oom_age_s=%s' \
    "$SNAP_MEM_AVAIL_KB" "$SNAP_MEM_USED_PCT" "$SNAP_SWAP_USED_KB" \
    "$SNAP_LOAD1" "$SNAP_LOAD5" \
    "$IFACE" "$SNAP_IFACE_STATE" "$SNAP_IFACE_IP" \
    "$SNAP_GW" "$SNAP_GW_LOSS" "$SNAP_GW_RTT" \
    "$SNAP_SSH_COUNT" "$oom_age"
}

prune_recent_disconnects() {
  local now cutoff tmp
  now="$(date +%s)"
  cutoff=$((now - 120))
  tmp="$(mktemp)"
  while IFS='|' read -r epoch rest; do
    [ -z "${epoch:-}" ] && continue
    if [ "$epoch" -ge "$cutoff" ] 2>/dev/null; then
      printf '%s|%s\n' "$epoch" "$rest" >>"$tmp"
    fi
  done <"$RECENT_DISCONNECT_FILE" 2>/dev/null || true
  mv -f "$tmp" "$RECENT_DISCONNECT_FILE"
}

had_recent_received_disconnect() {
  # true if any Received disconnect in last 15s
  local now cutoff
  now="$(date +%s)"
  cutoff=$((now - 15))
  while IFS='|' read -r epoch _kind; do
    [ -z "${epoch:-}" ] && continue
    if [ "$epoch" -ge "$cutoff" ] 2>/dev/null; then
      return 0
    fi
  done <"$RECENT_DISCONNECT_FILE" 2>/dev/null || true
  return 1
}

note_received_disconnect() {
  local kind="$1"
  printf '%s|%s\n' "$(date +%s)" "$kind" >>"$RECENT_DISCONNECT_FILE"
}

process_auth_line() {
  local line="$1"
  # Only care about sshd lines
  case "$line" in
    *sshd*) ;;
    *) return 0 ;;
  esac

  local ip port reason likely=""
  local oom_age
  oom_age="$(last_oom_age_s)"
  if [ "$oom_age" -ge 0 ] && [ "$oom_age" -le "$OOM_SSH_WINDOW_SEC" ]; then
    likely=" likely_cause=oom"
  fi

  if [[ "$line" =~ Accepted[[:space:]]+(password|publickey)[[:space:]]+for[[:space:]]+([^[:space:]]+)[[:space:]]+from[[:space:]]+([^[:space:]]+)[[:space:]]+port[[:space:]]+([0-9]+) ]]; then
    log_line INFO "component=ssh event=session_start ssh_reason=session_start user=${BASH_REMATCH[2]} ip=${BASH_REMATCH[3]} port=${BASH_REMATCH[4]} auth=${BASH_REMATCH[1]}"
    return 0
  fi

  if [[ "$line" =~ Connection[[:space:]]+closed[[:space:]]+by[[:space:]]+authenticating[[:space:]]+user[[:space:]]+([^[:space:]]+)[[:space:]]+([^[:space:]]+)[[:space:]]+port[[:space:]]+([0-9]+)[[:space:]]+\[preauth\] ]]; then
    log_line INFO "component=ssh event=preauth_closed ssh_reason=preauth_closed user=${BASH_REMATCH[1]} ip=${BASH_REMATCH[2]} port=${BASH_REMATCH[3]}"
    return 0
  fi

  if [[ "$line" =~ Timeout,[[:space:]]+client[[:space:]]+not[[:space:]]+responding ]]; then
    log_line WARN "component=ssh event=timeout ssh_reason=client_timeout $(snapshot_kv)${likely}"
    return 0
  fi

  # Received disconnect from IP port PORT:CODE: reason
  if [[ "$line" =~ Received[[:space:]]+disconnect[[:space:]]+from[[:space:]]+([^[:space:]]+)[[:space:]]+port[[:space:]]+([0-9]+):([0-9]+):[[:space:]]*(.*) ]]; then
    ip="${BASH_REMATCH[1]}"
    port="${BASH_REMATCH[2]}"
    local code="${BASH_REMATCH[3]}"
    local msg="${BASH_REMATCH[4]}"
    if [ "$code" = "11" ] || [[ "$msg" == *"disconnected by user"* ]]; then
      reason=client_exit
      note_received_disconnect "$reason"
      log_line INFO "component=ssh event=disconnect ssh_reason=${reason} ip=${ip} port=${port} code=${code} msg=${msg}"
    else
      reason=protocol_error
      note_received_disconnect "$reason"
      log_line WARN "component=ssh event=disconnect ssh_reason=${reason} ip=${ip} port=${port} code=${code} msg=${msg} $(snapshot_kv)${likely}"
    fi
    return 0
  fi

  # Disconnected from user NAME IP port PORT  (without Received disconnect nearby -> abnormal)
  if [[ "$line" =~ Disconnected[[:space:]]+from[[:space:]]+user[[:space:]]+([^[:space:]]+)[[:space:]]+([^[:space:]]+)[[:space:]]+port[[:space:]]+([0-9]+) ]]; then
    if had_recent_received_disconnect; then
      # Pair with Received disconnect; skip duplicate noise (already logged)
      return 0
    fi
    log_line WARN "component=ssh event=disconnect ssh_reason=abnormal_drop user=${BASH_REMATCH[1]} ip=${BASH_REMATCH[2]} port=${BASH_REMATCH[3]} $(snapshot_kv)${likely}"
    return 0
  fi

  # session closed without a matching disconnect nearby
  if [[ "$line" =~ pam_unix\(sshd:session\):[[:space:]]+session[[:space:]]+closed[[:space:]]+for[[:space:]]+user[[:space:]]+([^[:space:]]+) ]]; then
    if had_recent_received_disconnect; then
      return 0
    fi
    log_line WARN "component=ssh event=session_closed ssh_reason=session_killed user=${BASH_REMATCH[1]} $(snapshot_kv)${likely}"
    return 0
  fi
}

process_auth_new() {
  local chunk
  chunk="$(read_new_bytes "$AUTH_LOG" "$AUTH_OFFSET_FILE" || true)"
  [ -z "${chunk:-}" ] && return 0
  prune_recent_disconnects
  while IFS= read -r line; do
    [ -z "$line" ] && continue
    process_auth_line "$line"
  done <<<"$chunk"
}

process_oom_line() {
  local line="$1"
  case "$line" in
    *"invoked oom-killer"*|*"Out of memory: Killed process"*)
      date +%s >"$LAST_OOM_EPOCH_FILE"
      # Extract process name / pid / rss if present
      local detail
      detail="$(printf '%s' "$line" | sed -n 's/.*Out of memory: //p; t; s/.*\] //p')"
      log_line CRIT "component=oom event=kill detail=${detail:-$line} $(snapshot_kv)"
      ;;
  esac
}

process_kern_new() {
  local chunk
  chunk="$(read_new_bytes "$KERN_LOG" "$KERN_OFFSET_FILE" || true)"
  [ -z "${chunk:-}" ] && return 0
  while IFS= read -r line; do
    [ -z "$line" ] && continue
    case "$line" in
      *oom*|*"Out of memory"*|*oom-killer*) process_oom_line "$line" ;;
    esac
  done <<<"$chunk"
}

# Also watch dmesg for OOM that may not yet be in kern.log (ring buffer)
DMESG_SEQ_FILE="$STATE_DIR/dmesg.seq"
check_dmesg_oom() {
  local last_seq cur
  last_seq="$(read_offset "$DMESG_SEQ_FILE")"
  # Use --since relative if available; else scan recent lines
  while IFS= read -r line; do
    [ -z "$line" ] && continue
    case "$line" in
      *"Out of memory"*|*"oom-killer"*)
        # Deduplicate vs kern.log: only log if last_oom older than 2s or unset
        local age
        age="$(last_oom_age_s)"
        if [ "$age" -lt 0 ] || [ "$age" -gt 2 ]; then
          process_oom_line "$line"
        fi
        ;;
    esac
  done < <(dmesg -T 2>/dev/null | tail -n 30)
  write_offset "$DMESG_SEQ_FILE" "$(date +%s)"
}

periodic_report() {
  update_snapshot
  local level=DEBUG
  local notes=()

  if [ "$SNAP_MEM_AVAIL_KB" -lt "$MEM_CRIT_KB" ]; then
    level=CRIT
    notes+=("mem_crit")
  elif [ "$SNAP_MEM_AVAIL_KB" -lt "$MEM_WARN_KB" ]; then
    level=WARN
    notes+=("mem_warn")
  fi

  # load1 may be float; compare via awk
  if awk -v l="$SNAP_LOAD1" -v w="$LOAD_WARN" 'BEGIN {exit !(l+0 > w)}'; then
    if [ "$level" = "DEBUG" ]; then level=WARN; fi
    notes+=("load_high")
  fi

  if [ "$SNAP_IFACE_STATE" != "up" ]; then
    if [ "$level" = "DEBUG" ]; then level=WARN; fi
    notes+=("iface_down")
  fi

  if [ "$SNAP_GW" != "none" ] && [ "$SNAP_GW_LOSS" != "na" ]; then
    if awk -v x="$SNAP_GW_LOSS" 'BEGIN {exit !(x+0 > 0)}'; then
      if [ "$level" = "DEBUG" ]; then level=WARN; fi
      notes+=("gw_loss")
    fi
  fi

  local note_str=""
  if [ "${#notes[@]}" -gt 0 ]; then
    note_str=" notes=$(IFS=,; echo "${notes[*]}")"
  fi

  # Always log WARN/CRIT; DEBUG only every 10th cycle to keep log small
  PERIODIC_N=$((PERIODIC_N + 1))
  if [ "$level" != "DEBUG" ] || [ $((PERIODIC_N % 10)) -eq 0 ]; then
    log_line "$level" "component=periodic event=snapshot${note_str} $(snapshot_kv)"
  fi
}

PERIODIC_N=0

boot_check() {
  local boot_id uptime_s
  boot_id="$(cat /proc/sys/kernel/random/boot_id 2>/dev/null || echo unknown)"
  uptime_s="$(awk '{print int($1)}' /proc/uptime)"
  log_line INFO "component=boot event=monitor_start boot_id=${boot_id} uptime_s=${uptime_s} iface=${IFACE} interval_s=${INTERVAL_SEC}"

  local unclean=false
  if dmesg 2>/dev/null | grep -qiE 'journal.*corrupt|uncleanly shut down|EXT4-fs.*error|clearing orphan'; then
    unclean=true
  fi
  if [ "$unclean" = true ]; then
    log_line WARN "component=boot previous_unclean_shutdown=true boot_id=${boot_id}"
  fi

  # Seed offsets at EOF so we only see new events after start
  write_offset "$AUTH_OFFSET_FILE" "$(file_size "$AUTH_LOG")"
  write_offset "$KERN_OFFSET_FILE" "$(file_size "$KERN_LOG")"
}

cleanup() {
  log_line INFO "component=boot event=monitor_stop"
  exit 0
}
trap cleanup TERM INT

boot_check
update_snapshot
log_line INFO "component=periodic event=initial $(snapshot_kv)"

while true; do
  process_auth_new
  process_kern_new
  check_dmesg_oom
  periodic_report
  # Sleep in small chunks so SIGTERM is responsive
  slept=0
  while [ "$slept" -lt "$INTERVAL_SEC" ]; do
    sleep 1
    slept=$((slept + 1))
    # Drain auth/oom more frequently than full periodic (every 5s)
    if [ $((slept % 5)) -eq 0 ]; then
      process_auth_new
      process_kern_new
    fi
  done
done
