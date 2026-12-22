#!/bin/sh
# Install (or with "remove", take away) the start-up service that keeps the GPU at its top clock.
#   sh vision/jetson/install_gpu_clock.sh          install, switch on now and at every boot
#   sh vision/jetson/install_gpu_clock.sh remove   switch off, back to the normal lowest clock, delete
set -e
NAME=p6v-gpu-clock.service
D=/sys/class/devfreq/17000000.gpu
if [ "$1" = remove ]; then
    sudo systemctl disable --now "$NAME" || true
    sudo rm -f "/etc/systemd/system/$NAME"
    sudo systemctl daemon-reload
else
    sudo cp "$(dirname "$0")/$NAME" "/etc/systemd/system/$NAME"
    sudo systemctl daemon-reload
    sudo systemctl enable --now "$NAME"
fi
echo "GPU clock now: min $(cat $D/min_freq), max $(cat $D/max_freq); service: $(systemctl is-enabled $NAME 2>/dev/null || echo not installed)"
