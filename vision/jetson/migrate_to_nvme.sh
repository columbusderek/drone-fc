#!/usr/bin/env bash
# Copy the running JetPack 6 system from the microSD card to the NVMe SSD and make
# the SSD bootable. The SD card is only READ: it stays a working fallback system.
# Run on the Jetson:  sudo bash migrate_to_nvme.sh
# Afterwards: reboot, press Esc at the NVIDIA logo, Boot Manager -> pick the NVMe entry.
set -euo pipefail

NVME=/dev/nvme0n1
MNT=/mnt/nvme_root
ESP_MB=256

die() { echo "ERROR: $*" >&2; exit 1; }
[ "$(id -u)" -eq 0 ] || die "run with sudo"
command -v sgdisk >/dev/null || { echo "Installing gdisk..."; apt-get install -y gdisk; }
command -v rsync  >/dev/null || apt-get install -y rsync

# 1. Checks -----------------------------------------------------------------
ROOTDEV=$(findmnt -no SOURCE /)
echo "Running from: $ROOTDEV"
[[ "$ROOTDEV" == /dev/mmcblk0p* ]] || die "root is not on the SD card ($ROOTDEV); nothing to migrate"
[ -b "$NVME" ] || die "$NVME not found"
grep -q "REVISION: 4.4" /etc/nv_tegra_release || echo "WARNING: not L4T 36.4.4 - continuing anyway"

SD_ESP=$(lsblk -lnpo NAME,PARTLABEL /dev/mmcblk0 | awk '$2=="esp"{print $1}')
[ -b "$SD_ESP" ] || die "could not find the SD card's 'esp' partition"
echo "SD EFI partition: $SD_ESP"

if lsblk -lnpo NAME "$NVME" | grep -q "${NVME}p"; then
  echo; lsblk "$NVME"
  die "$NVME already has partitions. Wipe it yourself first if you really want to replace them."
fi

USED=$(df -B1M --output=used / | tail -1); NVME_MB=$(( $(blockdev --getsize64 $NVME) / 1048576 ))
echo "System uses ${USED} MB; SSD is ${NVME_MB} MB."
[ "$USED" -lt $(( NVME_MB - ESP_MB - 1024 )) ] || die "SSD too small"

echo; echo "This ERASES $NVME ($(lsblk -dno MODEL $NVME)) and copies the system onto it."
read -r -p "Type YES to continue: " ok; [ "$ok" = "YES" ] || die "cancelled"

# 2. Partition: p1 APP (Linux root), p2 esp (EFI) ------------------------------
sgdisk --zap-all "$NVME"
sgdisk -n 1:0:-${ESP_MB}M -t 1:8300 -c 1:APP \
       -n 2:0:0          -t 2:EF00 -c 2:esp "$NVME"
partprobe "$NVME"; sleep 2
P1=${NVME}p1; P2=${NVME}p2
[ -b "$P1" ] && [ -b "$P2" ] || die "new partitions did not appear"

# 3. EFI partition: exact copy of the SD card's (holds the L4T boot launcher) --
dd if="$SD_ESP" of="$P2" bs=1M status=progress conv=fsync

# 4. Root filesystem: copy the running system --------------------------------
mkfs.ext4 -F -L APP "$P1"
mkdir -p "$MNT"; mount "$P1" "$MNT"
trap 'umount "$MNT" 2>/dev/null || true' EXIT
rsync -aAXHx --numeric-ids --info=progress2 \
  --exclude=/proc/* --exclude=/sys/* --exclude=/dev/* --exclude=/run/* \
  --exclude=/tmp/* --exclude=/mnt/* --exclude=/media/* --exclude=/lost+found \
  / "$MNT"/
sync

# 5. Boot config on the SSD: root=/dev/nvme0n1p1 --------------------------------
EXT="$MNT/boot/extlinux/extlinux.conf"
[ -f "$EXT" ] || die "no extlinux.conf on the copy"
cp "$EXT" "$EXT.sd_backup"
sed -i -E "s#root=[^ ]+#root=$P1#g" "$EXT"
echo; echo "extlinux.conf APPEND lines on the SSD now read:"; grep -n "APPEND" "$EXT"
grep -q "root=$P1" "$EXT" || die "failed to set root= in extlinux.conf"
grep -q "mmcblk0" "$MNT/etc/fstab" && echo "WARNING: /etc/fstab on the SSD mentions mmcblk0 - check it" || true

umount "$MNT"; trap - EXIT
echo
echo "Done. The SD card was not changed."
echo "Next: sudo reboot, press Esc at the NVIDIA logo, Boot Manager -> choose the NVMe entry."
echo "Then check with:  findmnt -no SOURCE /   (should print $P1)"
