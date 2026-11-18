#!/usr/bin/env bash
# Waits for the loader's fastboot, checks that system.apfs really landed at the
# start of the darwin partition, and only then starts the kernel.
set -u
cd /d/Mix2S-iOS || exit 1
FB=./platform-tools/fastboot.exe
OUT=tmp/verify
LOG=$OUT/watch.log
mkdir -p "$OUT"
: > "$LOG"

say() { echo "[$(date +%H:%M:%S)] $*" | tee -a "$LOG"; }

say "等待 loader（最长 12 分钟）..."
found=0
for i in $(seq 1 720); do
	if $FB devices 2>&1 | grep -q fastboot; then
		if $FB oem stagedump darwin 0 4 2>&1 | grep -q OKAY; then
			found=1
			say "loader 就绪（第 $((i/2)) 秒）"
			break
		fi
	fi
	sleep 2
done

if [ "$found" -eq 0 ]; then
	say "超时：没有等到 loader"
	exit 1
fi

rm -f "$OUT/darwin-head.bin"
if ! $FB get_staged "$OUT/darwin-head.bin" 2>&1 | tee -a "$LOG" | tail -1; then
	say "get_staged 失败"
	exit 1
fi

if [ ! -s "$OUT/darwin-head.bin" ]; then
	say "回读为空"
	exit 1
fi

python3 - "$OUT/darwin-head.bin" "$LOG" <<'PY'
import sys
p, log = sys.argv[1], sys.argv[2]
d = open(p, 'rb').read()
want = bytes.fromhex('98db1a115bd7a8a4')
lines = []
lines.append('回读 %d 字节' % len(d))
lines.append('实际头 16 字节: ' + d[:16].hex())
lines.append('期望头 16 字节: 98db1a115bd7a8a40100000000000000')
ok = d[:8] == want
lines.append('NXSB 偏移 32: %s' % (d[32:36] if len(d) > 36 else b'-'))
lines.append('结论: ' + ('MATCH' if ok else 'MISMATCH'))
txt = '\n'.join(lines)
print(txt)
open(log, 'a').write(txt + '\n')
sys.exit(0 if ok else 2)
PY
rc=$?

if [ "$rc" -ne 0 ]; then
	say "darwin 头不匹配 —— 不启动内核，停在 fastboot 等人工判断"
	exit 2
fi

say "darwin 头匹配，启动内核"
$FB oem run 2>&1 | tee -a "$LOG" | tail -3

say "内核已启动，等 90 秒后抓日志"
sleep 90
$FB oem log 2>&1 | tail -1 >> "$LOG"
$FB get_staged "$OUT/kernel-log.txt" 2>&1 | tail -1 >> "$LOG"
if [ -s "$OUT/kernel-log.txt" ]; then
	say "日志已存 $OUT/kernel-log.txt ($(wc -c < "$OUT/kernel-log.txt") 字节)"
else
	say "日志为空（内核可能还在跑，或用 oem log 再取一次）"
fi
say "完成"
