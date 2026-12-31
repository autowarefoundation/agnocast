#!/bin/sh
# /init of the initramfs that .github/workflows/kunit-coverage.yaml boots. The built-in KUnit suite
# has already run by now, so this only hands the results to the host and powers off.
mount -t proc none /proc
mount -t sysfs none /sys
mount -t debugfs none /sys/kernel/debug
mount -t 9p -o trans=virtio,version=9p2000.L hostshare /mnt

dmesg > /mnt/dmesg.txt
# The tree under gcov/ mirrors the absolute build path. The counters of the tests are left out.
find /sys/kernel/debug/gcov -path '*/drivers/agnocast/*.gcda' ! -path '*/agnocast_kunit/*' \
  -exec cp {} /mnt/ \;

sync
poweroff -f
