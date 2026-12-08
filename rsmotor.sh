#!/bin/bash
# RobStride (灵足时代) 电机 CAN 工具
# 用法: rsmotor.sh <命令> [参数]
#   ack                 检查总线上是否有节点应答
#   scan                扫描电机(ID 0-255)，输出 CAN ID 和 MCU ID
#   stat <id>           读运行模式(0x7005)和位置(0x7014)
#   enable <id>         使能
#   disable <id>        失能
#   move <id> <rad> [kp] [kd]   转到目标角度 (默认 kp=15 kd=0.8)
#   hold <id> <rad> [秒]        保持角度 (默认1.2秒)
#
# 环境变量: CAN_DEV(默认can0) CAN_BR(默认1000000)
# 例: rsmotor.sh scan
#     rsmotor.sh move 1 0.15
#     rsmotor.sh hold 3 0.1 3

DEV=${CAN_DEV:-can0}
BR=${CAN_BR:-1000000}
MASTER=0xFD

die() { echo "错误: $*" >&2; exit 1; }
need_root() { [ "$(id -u)" = "0" ] || die "需要 root 权限"; }

ensure_up() {
  ip link show "$DEV" >/dev/null 2>&1 || die "$DEV 不存在"
  if ! ip -o link show "$DEV" | grep -q 'UP'; then
    ip link set "$DEV" down 2>/dev/null
    ip link set "$DEV" type can loopback off listen-only off 2>/dev/null
    ip link set "$DEV" up type can bitrate "$BR" sample-point 0.750 sjw 1 2>/dev/null \
      || die "无法拉起 $DEV @ $BR"
    sleep 1
  fi
}

f2u() { awk -v x="$1" -v lo="$2" -v hi="$3" -v b="$4" 'BEGIN{
  if(x>hi)x=hi; if(x<lo)x=lo; printf "%d",(x-lo)*((2^b)-1)/(hi-lo) }'; }

tec() { ip -details link show "$DEV" 2>/dev/null \
        | sed -n 's/.*berr-counter tx \([0-9]*\) rx \([0-9]*\).*/\1/p' | head -1; }

# 解析反馈帧位置: 扩展ID = 02 80 <id> FD, data[0..1] 大端, 映射 [-12.5,12.5]
parse_pos() {
  awk -v h="$1" -v l="$2" 'BEGIN{
    v = ("0x" h) * 256 + ("0x" l);
    printf "%.4f", 25*v/65535 - 12.5 }'
}

cmd_ack() {
  need_root; ensure_up
  ip link set "$DEV" down 2>/dev/null; sleep 0.7
  ip link set "$DEV" up type can bitrate "$BR" sample-point 0.750 sjw 1 2>/dev/null
  sleep 1.0
  local t0 t1
  t0=$(tec)
  cansend "$DEV" "$(printf '%08X' $(( MASTER<<8 | 1 )))#0000000000000000" 2>/dev/null
  sleep 0.5
  t1=$(tec)
  echo "TEC: ${t0:-?} -> ${t1:-?}"
  if [ "$t1" = "0" ]; then
    echo "结果: 有 ACK —— 总线上有节点应答"
    return 0
  else
    echo "结果: 无 ACK —— 无节点应答(未上电/线未通/CAN_H-L反接/波特率不符)"
    return 1
  fi
}

cmd_scan() {
  need_root; ensure_up
  local log=/tmp/.rsmotor_scan.$$
  candump -t d "$DEV" > "$log" 2>&1 &
  local cdp=$!
  sleep 0.8
  local id ext
  for id in $(seq 0 255); do
    ext=$(printf '%08X' $(( MASTER<<8 | id )))
    cansend "$DEV" "${ext}#0000000000000000" 2>/dev/null
    sleep 0.006
  done
  sleep 2.0
  kill $cdp 2>/dev/null; wait $cdp 2>/dev/null

  # 应答帧扩展ID低字节=0xFE, bits15:8=电机ID => 形如 0000idFE
  local found=0
  local idlist
  idlist=$(awk '$3 ~ /^0000[0-9A-F][0-9A-F]FE$/ {print $3}' "$log" | grep -v '^0000FDFE$' | grep -v '^0000FEFE$' | sort -u)
  if [ -z "$idlist" ]; then
    echo "未发现电机(0-255 全无应答)"
    echo "提示: 先运行 '$0 ack' 确认电气连接"
    rm -f "$log"; return 1
  fi
  echo "发现电机:"
  for eid in $idlist; do
    local did mcu frame
    did=$(( (0x${eid} >> 8) & 0xFF ))
    frame=$(awk -v e="$eid" '$3 == e' "$log" | head -1)
    mcu=$(echo "$frame" | grep -o '\[8\].*' | sed 's/\[8\] *//')
    echo "  CAN ID = $did   (应答帧 0x$eid)"
    echo "    MCU: $mcu"
    found=1
  done
  rm -f "$log"
  [ "$found" = "1" ] && return 0 || return 1
}

cmd_stat() {
  local id=$1; [ -n "$id" ] || die "用法: $0 stat <id>"
  need_root; ensure_up
  local log=/tmp/.rsmotor_stat.$$
  candump -t d "$DEV" > "$log" 2>&1 &
  local cdp=$!
  sleep 0.7
  local idx ext
  for idx in 7005 7014; do
    ext=$(printf '%08X' $(( 0x11<<24 | MASTER<<8 | id )))
    le=${idx:2:2}${idx:0:2}
    cansend "$DEV" "${ext}#${le}00000000000000" 2>/dev/null
    sleep 0.5
  done
  sleep 0.3
  kill $cdp 2>/dev/null; wait $cdp 2>/dev/null

  # 应答帧扩展ID: 11 00 <id> FD => 十六进制 11 00 id FD
  local want
  want=$(printf '1100%02XFD' "$id")
  local rsp
  rsp=$(awk -v w="$want" '$3 == w' "$log")
  if [ -z "$rsp" ]; then
    echo "无应答 (ID=$id)，确认 ID 是否正确"
    rm -f "$log"; return 1
  fi

  echo "$rsp" | while IFS= read -r line; do
    local data index b4 b5 b6 b7 raw
    data=$(echo "$line" | grep -o '\[8\].*' | sed 's/\[8\] *//')
    index=$(echo "$data" | awk '{print $1 $2}')
    case "$index" in
      0570) echo "  运行模式 0x7005 = $(echo "$data" | awk '{print $5}')  (0=运控 1=PP位置 2=速度 3=电流 4=零点 5=CSP)" ;;
      1470)
        raw=$(echo "$data" | awk '{print $5 $6 $7 $8}')
        echo "  位置 0x7014 = $(printf '%s' "$raw" | xxd -r -p | od -An -f | tr -d ' ') rad"
        ;;
      *) echo "  0x$index : $data" ;;
    esac
  done
  rm -f "$log"
}

send_move() {
  local id=$1 tgt=$2 kp=${3:-15} kd=${4:-0.8} n=${5:-60}
  local A V KP KD TQ EXT PAY i
  A=$(f2u "$tgt" -12.5 12.5 16); V=$(f2u 0 -44 44 16)
  KP=$(f2u "$kp" 0 500 16);      KD=$(f2u "$kd" 0 5 16)
  TQ=$(f2u 0 -17 17 16)
  EXT=$(printf '%08X' $(( 1<<24 | TQ<<8 | id )))
  PAY=$(printf '%04X%04X%04X%04X' "$A" "$V" "$KP" "$KD")
  for i in $(seq 1 "$n"); do
    cansend "$DEV" "${EXT}#${PAY}" 2>/dev/null
    sleep 0.02
  done
}

cmd_enable() {
  local id=$1; [ -n "$id" ] || die "用法: $0 enable <id>"
  need_root; ensure_up
  cansend "$DEV" "$(printf '%08X' $(( 0x03<<24 | MASTER<<8 | id )))#0000000000000000"
  echo "已发送使能 (ID=$id)"
}

cmd_disable() {
  local id=$1; [ -n "$id" ] || die "用法: $0 disable <id>"
  need_root; ensure_up
  cansend "$DEV" "$(printf '%08X' $(( 0x04<<24 | MASTER<<8 | id )))#0000000000000000"
  echo "已发送失能 (ID=$id)"
}

cmd_move() {
  local id=$1 tgt=$2 kp=${3:-15} kd=${4:-0.8}
  [ -n "$tgt" ] || die "用法: $0 move <id> <rad> [kp] [kd]"
  need_root; ensure_up

  local log=/tmp/.rsmotor_move.$$
  candump -t d "$DEV" > "$log" 2>&1 &
  local cdp=$!
  sleep 0.6
  send_move "$id" "$tgt" "$kp" "$kd" 60
  sleep 0.4
  kill $cdp 2>/dev/null; wait $cdp 2>/dev/null

  # 反馈帧扩展ID: 02 80 <id> FD
  local want
  want=$(printf '0280%02XFD' "$id")
  local fb
  fb=$(awk -v w="$want" '$3 == w' "$log" | tail -1)
  if [ -n "$fb" ]; then
    local data b1 b2 raw val
    data=$(echo "$fb" | grep -o '\[8\].*' | sed 's/\[8\] *//')
    b1=$(echo "$data" | awk '{print $1}'); b2=$(echo "$data" | awk '{print $2}')
    val=$(parse_pos "$b1" "$b2")
    echo "目标: ${tgt} rad"
    echo "实测: ${val} rad"
    echo "误差: $(awk -v a="$tgt" -v b="$val" 'BEGIN{printf "%.4f", a-b}') rad"
  else
    echo "目标: ${tgt} rad"
    echo "未收到反馈帧 —— 电机可能未使能, 先运行 '$0 enable $id'"
    rm -f "$log"; return 1
  fi
  rm -f "$log"
}

cmd_hold() {
  local id=$1 tgt=$2 secs=${3:-1.2} kp=${4:-15} kd=${5:-0.8}
  [ -n "$tgt" ] || die "用法: $0 hold <id> <rad> [秒] [kp] [kd]"
  need_root; ensure_up
  local n
  n=$(awk -v s="$secs" 'BEGIN{printf "%d", s/0.02}')
  echo "保持 ${tgt} rad 约 ${secs}s (${n}帧)..."
  send_move "$id" "$tgt" "$kp" "$kd" "$n"
  echo "完成"
}

case "$1" in
  ack)     cmd_ack ;;
  scan)    cmd_scan ;;
  stat)    shift; cmd_stat "$@" ;;
  enable)  shift; cmd_enable "$@" ;;
  disable) shift; cmd_disable "$@" ;;
  move)    shift; cmd_move "$@" ;;
  hold)    shift; cmd_hold "$@" ;;
  *)       sed -n '2,18p' "$0" | sed 's/^# \{0,1\}//'; exit 1 ;;
esac
