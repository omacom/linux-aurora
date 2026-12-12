#!/bin/bash
# SPDX-License-Identifier: GPL-2.0-only
#
# Boot a release kernel under QEMU (virt machine) and load every module it ships.
#
# Usage: kernel-smoke-qemu.sh <Image.gz> <modules.tar.zst> <busybox> <outdir>
# SMOKE_SHARDS selects the number of partitions (default: one). Set
# SMOKE_SHARD_INDEX to boot only that partition and leave raw logs for collection.
#
# Loading a KUnit module runs its suites, so this also runs every KUnit suite the
# configuration builds as a module. The Apple drivers find no hardware under
# QEMU and only register themselves; real hardware is covered by the lab gate.
#
# .github/scripts/kernel-smoke-expected.txt lists modules that are not loaded
# (skip) or are known not to load or to fail under QEMU (fail), and KUnit suites
# known to fail (kunit), each with a reason. A module whose init returns -ENODEV
# or -ENXIO (no such device: it probed for hardware QEMU does not have) counts as
# loaded correctly. Anything else that fails to load, hangs, oopses, warns or
# panics fails the run.

set -euo pipefail

IMG=$(realpath "$1")
MODS=$(realpath "$2")
BUSYBOX=$(realpath "$3")
OUT=$(realpath -m "$4")
HERE=$(dirname "$(realpath "$0")")
EXPECTED=$HERE/kernel-smoke-expected.txt
QEMU_TIMEOUT=${QEMU_TIMEOUT:-9000}
# Per-module watchdog. Compute-heavy KUnit suites (raid6) need more than two
# minutes under emulation on the hosted ARM runners.
MOD_TIMEOUT=${MOD_TIMEOUT:-300}
if [[ ! "$MOD_TIMEOUT" =~ ^[0-9]+$ ]]; then
	echo "MOD_TIMEOUT must be a whole number of seconds" >&2
	exit 2
fi

SHARDS=${SMOKE_SHARDS:-1}
if [[ ! "$SHARDS" =~ ^([1-9]|1[0-6])$ ]]; then
	echo "SMOKE_SHARDS must be between 1 and 16" >&2
	exit 2
fi

first=0
last=$((SHARDS - 1))
if [[ -v SMOKE_SHARD_INDEX ]]; then
	if [[ ! "$SMOKE_SHARD_INDEX" =~ ^(0|[1-9]|1[0-5])$ ]] || (( SMOKE_SHARD_INDEX >= SHARDS )); then
		echo "SMOKE_SHARD_INDEX must identify a partition in SMOKE_SHARDS" >&2
		exit 2
	fi
	first=$SMOKE_SHARD_INDEX
	last=$SMOKE_SHARD_INDEX
fi

mkdir -p "$OUT"
R=$(mktemp -d "$OUT/initramfs.XXXXXX")
trap 'rm -rf "$R"' EXIT

# Provide the kernel module helper as well as the init script's applets.
mkdir -p "$R"/{bin,sbin,usr/bin,usr/sbin,dev,proc,sys,tmp,etc}
install -m 0755 "$BUSYBOX" "$R/bin/busybox"
ln -s /bin/busybox "$R/sbin/modprobe"
ln -s /bin/busybox "$R/usr/sbin/modprobe"
tar --zstd -xf "$MODS" -C "$R"
KREL=$(ls "$R/lib/modules")
# skip entries may be shell globs (speakup_*); expand them against modules.order.
mapfile -t SKIPPAT < <(awk '$1 == "skip" { print $2 }' "$EXPECTED")
while read -r path; do
	m=${path##*/}; m=${m%%.ko*}
	for pat in "${SKIPPAT[@]}"; do
		# shellcheck disable=SC2053
		if [[ $m == $pat ]]; then echo "$m"; break; fi
	done
done < "$R/lib/modules/$KREL/modules.order" > "$R/etc/smoke-skip"
echo "skipping $(wc -l < "$R/etc/smoke-skip") modules"

mkdir -p "$OUT/shards"
cp "$R/lib/modules/$KREL/modules.order" "$OUT/modules.order"
awk -v shards="$SHARDS" -v out="$OUT/shards" -f "$HERE/kernel-smoke-plan.awk" "$OUT/modules.order"
for ((shard=first; shard<=last; shard++)); do
	cp "$OUT/shards/modules.$shard" "$R/etc/"
done

cat > "$R/init" <<EOF
#!/bin/busybox sh
/bin/busybox --install -s /bin
mount -t proc proc /proc
mount -t sysfs sysfs /sys
mount -t devtmpfs devtmpfs /dev
# The virtio port is announced asynchronously. The host's boot watchdog
# also bounds this wait. Keep the test stream off the printk console.
while [ ! -c /dev/vport0p1 ]; do sleep 0.1; done
exec > /dev/vport0p1
shard=0
for arg in \$(cat /proc/cmdline); do
	case "\$arg" in aurora_smoke_shard=*) shard=\${arg#*=} ;; esac
done
order="/etc/modules.\$shard"
echo "SMOKE-SHARD \$shard/$SHARDS"
echo "SMOKE-BEGIN \$(uname -r) \$(grep -c . "\$order") modules"
while read -r path; do
	m=\${path##*/}; m=\${m%%.ko*}
	if grep -qxF "\$m" /etc/smoke-skip; then echo "SMOKE-SKIP \$m"; continue; fi
	echo "smoke-load \$m" > /dev/kmsg
	# Keep the completion channel private to this modprobe. A timed-out
	# loader can never supply a result for a later module.
	rm -f /tmp/out
	mkfifo /tmp/result || exit 1
	exec 3<>/tmp/result
	rm /tmp/result
	(
		modprobe "\$m" > /tmp/out 2>&1 3>&- &
		load_pid=\$!
		trap 'kill -KILL "\$load_pid" 2>/dev/null; exit 1' TERM
		wait "\$load_pid"
		printf '%s\n' "\$?" >&3
	) &
	pid=\$!
	if ! IFS= read -r -t "$MOD_TIMEOUT" status <&3; then
		kill -TERM "\$pid" 2>/dev/null
		exec 3>&-
		echo "SMOKE-HANG \$m"
		continue
	fi
	exec 3>&-
	wait "\$pid"
	if [ "\$status" -eq 0 ]; then echo "SMOKE-OK \$m"
	elif grep -q "No such device" /tmp/out; then echo "SMOKE-NODEV \$m"
	else echo "SMOKE-FAIL \$m \$(head -c 300 /tmp/out | tr '\n' ' ')"; fi
done < "\$order"
echo SMOKE-DMESG-BEGIN
dmesg
echo SMOKE-DMESG-END
echo SMOKE-END
poweroff -f
EOF
chmod 0755 "$R/init"

(cd "$R" && find . | LC_ALL=C sort | cpio -o -H newc --quiet | zstd -T0 -q -3 > "$OUT/initramfs.cpio.zst")
rm -rf "$R"; trap - EXIT

ACCEL=tcg
if [ -w /dev/kvm ] && [ "$(uname -m)" = aarch64 ]; then ACCEL=kvm; fi
# pauth-impdef: the architected pointer-authentication algorithm is slow to
# emulate, and this kernel signs every return address.
CPU=max,pauth-impdef=on; [ $ACCEL = kvm ] && CPU=host
echo "qemu: accel=$ACCEL kernel=$KREL"
run_shard() {
	local shard=$1 log="$OUT/shards/console.$1.log" results="$OUT/shards/results.$1.log"
	local pid boot_deadline start=$SECONDS status=0
	: > "$log"
	: > "$results"
	timeout -k 10 "$QEMU_TIMEOUT" qemu-system-aarch64 -M virt -accel "$ACCEL" -cpu "$CPU" -smp 4 -m 6G \
		-nographic -no-reboot -nic none -kernel "$IMG" -initrd "$OUT/initramfs.cpio.zst" \
		-chardev "file,id=smoke,path=${results//,/,,}" -device virtio-serial-pci \
		-device virtserialport,nr=1,chardev=smoke \
		-append "console=ttyAMA0 earlycon=pl011,0x09000000 rdinit=/init panic=-1 loglevel=4 log_buf_len=128M kunit.enable=1 aurora_smoke_shard=$shard" \
		>"$log" 2>&1 &
	pid=$!
	trap 'kill -TERM "$pid" 2>/dev/null || true' EXIT
	trap 'exit 1' INT TERM
	boot_deadline=$((SECONDS + 300))
	while kill -0 "$pid" 2>/dev/null && ! grep -q '^SMOKE-BEGIN ' "$results"; do
		if (( SECONDS >= boot_deadline )); then
			echo "qemu shard $shard: smoke init did not start within 300 seconds" >&2
			return 1
		fi
		sleep 2
	done
	wait "$pid" || status=$?
	trap - EXIT INT TERM
	echo "qemu shard $shard exited $status in $((SECONDS - start))s"
	return "$status"
}

pids=()
trap 'for pid in "${pids[@]}"; do kill -TERM "$pid" 2>/dev/null || true; done' EXIT
trap 'exit 1' INT TERM
for ((shard=first; shard<=last; shard++)); do
	run_shard "$shard" &
	pids+=("$!")
done
qemu_failed=0
for pid in "${pids[@]}"; do
	wait "$pid" || qemu_failed=1
done
trap - EXIT INT TERM

if [[ -v SMOKE_SHARD_INDEX ]]; then
	exit "$qemu_failed"
fi
python3 "$HERE/kernel-smoke-report.py" "$OUT" "$SHARDS" "$KREL" "$qemu_failed"
