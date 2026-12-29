#!/bin/bash
# 新 MainBoard に、機体ごとの電圧の表 (車輪を浮かせて一定の電圧をかけたときの定常の回転数) を書き込む。
# 置き場はセクター 7 の 0x194 (src/config/wheel_table_cal.h)。ファームウェアは起動するときに読み、
# モータードライバの較正が世代 2 の車輪にだけ使う。表が無い機体は、世代 2 用の共通の表で動く。
#
#   tools/set-wheel-table.sh r15-set3.json              ST-LINK で書き込む
#   INTERFACE=cmsis-dap tools/set-wheel-table.sh ...    DAPLink で書き込む
#   tools/set-wheel-table.sh --show                     今の表を表示する
#   tools/set-wheel-table.sh --clear                    消す (共通の表に戻す)
#   tools/set-wheel-table.sh --image old.bin new.bin <JSON | --show | --clear>
#                                                                基板につながず、0x200 byte の写しに対して同じことをする (試験用)
#
# JSON は ssl-RAVEN-Wing の /wheelparams に送る形 (internal/wheelparams) のうち、omegaPos と omegaNeg だけを読む。
# 車輪の名前は fl・bl・br・fr (モーター ID 1〜4)、値は 0.5・1.0・1.5・2.0・3.0・4.0 V の回転数 [rad/s] (逆転も正の数)。
# 表は、直した式の較正・進角 0.012 (上限 2.2 rad) の車輪で測ったものにする (較正の世代 2 の既定の値)。
# セクター 7 の先頭 0x200 byte (IMU の較正値・調整値・電池の換算) を読んで 0x194 からだけ差し替え、セクターを消して書き戻す。
set -euo pipefail
INTERFACE=${INTERFACE:-stlink}
OPENOCD=${OPENOCD:-$HOME/.platformio/packages/tool-openocd/bin/openocd}
SCRIPTS=${SCRIPTS:-$(dirname "$OPENOCD")/../openocd/scripts}
ocd() { "$OPENOCD" -s "$SCRIPTS" -f "interface/$INTERFACE.cfg" -f target/stm32f4x.cfg -c "gdb_port disabled" -c "telnet_port disabled" "$@"; }
tmp=$(mktemp -d); trap 'rm -rf "$tmp"' EXIT

offline=0
if [ "${1:-}" = "--image" ]; then
  [ $# -eq 4 ] || { echo "使い方: set-wheel-table.sh --image old.bin new.bin <JSON | --show | --clear>"; exit 2; }
  offline=1; old=$2; new=$3; shift 3
else
  old=$tmp/old.bin; new=$tmp/new.bin
  ocd -c init -c "dump_image $old 0x08060000 0x200" -c exit >/dev/null 2>&1 || { echo "STM に接続できません ($INTERFACE)"; exit 1; }
fi

rc=0
python3 - "$old" "$new" "$@" <<'PY' || rc=$?
import json, struct, sys
src, dst, args = sys.argv[1], sys.argv[2], sys.argv[3:]
img = bytearray(open(src, 'rb').read())
if len(img) != 0x200:
    sys.exit(f'写しが 0x200 byte でない ({len(img)} byte)')
MAGIC, VERSION, OFF, SIZE = 0x32425457, 1, 0x194, 108
VOLT = [0.5, 1.0, 1.5, 2.0, 3.0, 4.0]
WHEELS = ['fl', 'bl', 'br', 'fr']
LO, HI = 20.0, 45.0  # 1 V あたりの回転数の範囲 [rad/s/V] (ファームウェアと Wing と同じ)
def checksum(body):  # body は 104 byte
    s = 0x5A5A5A5A
    for (w,) in struct.iter_unpack('<I', body):
        s = (((s << 7) | (s >> 25)) & 0xFFFFFFFF) ^ w
    return s
def check(raw):  # raw は 48 個の整数 (rad/s × 100)。車輪 0〜3 の順に、正転 6 点・逆転 6 点
    for r in range(8):
        prev = 0
        for i in range(6):
            v = raw[r * 6 + i]
            name = f'{WHEELS[r // 2]} の{"逆転" if r % 2 else "正転"} {VOLT[i]} V'
            if v <= prev:
                return f'{name}: 電圧の順に増えていない ({v / 100} rad/s)'
            if not (LO * VOLT[i] * 100 <= v <= HI * VOLT[i] * 100):
                return f'{name}: {v / 100} rad/s は範囲 {LO * VOLT[i]:.0f}〜{HI * VOLT[i]:.0f} rad/s の外'
            prev = v
    return None
def show():
    m, ver = struct.unpack_from('<II', img, OFF)
    raw = list(struct.unpack_from('<48h', img, OFF + 8))
    (c,) = struct.unpack_from('<I', img, OFF + 104)
    if m == MAGIC and ver == VERSION and c == checksum(bytes(img[OFF:OFF + 104])) and check(raw) is None:
        print('保存されている表 [rad/s] (0.5・1.0・1.5・2.0・3.0・4.0 V):')
        for r in range(8):
            print(f'  {WHEELS[r // 2]} {"逆転" if r % 2 else "正転"}: ' + ' '.join(f'{v / 100:7.2f}' for v in raw[r * 6:r * 6 + 6]))
    else:
        print('表は保存されていません (較正が世代 2 の車輪は、共通の表で動きます)')
if args == ['--show']:
    show(); sys.exit(3)
if args == ['--clear']:
    img[OFF:OFF + SIZE] = b'\xff' * SIZE
elif len(args) == 1 and not args[0].startswith('-'):
    j = json.load(open(args[0]))
    raw = []
    for w in WHEELS:
        for key in ('omegaPos', 'omegaNeg'):
            row = j[key][w]
            if len(row) != 6:
                sys.exit(f'{key}.{w} が 6 点でない')
            raw += [round(float(v) * 100) for v in row]
    err = check(raw)
    if err:
        sys.exit(err)
    body = struct.pack('<II48h', MAGIC, VERSION, *raw)
    img[OFF:OFF + SIZE] = body + struct.pack('<I', checksum(body))
    show()
else:
    sys.exit('使い方: set-wheel-table.sh <値の JSON> | --show | --clear')
open(dst, 'wb').write(img)
PY
[ $rc -eq 3 ] && exit 0
[ $rc -ne 0 ] && exit $rc
[ $offline -eq 1 ] && { echo "写しを作りました: $new"; exit 0; }

ocd -c init -c "reset halt" -c "flash erase_sector 0 7 7" -c "program $new 0x08060000 verify" -c "reset run" -c exit 2>&1 | grep -E 'Verified|Error' || true
ocd -c init -c "dump_image $tmp/check.bin 0x08060000 0x200" -c exit >/dev/null 2>&1
cmp -s "$new" "$tmp/check.bin" && echo "書き込みました (STM を再起動しました)" || { echo "書き込みを確かめられませんでした"; exit 1; }
