#!/bin/bash
# setup_chrony.sh - one time per Pi (plan C3). R1 serves time to R2 / R3 on the lab network, no internet needed.
#
#   on R1:        sudo bash deploy/setup_chrony.sh server
#   on R2 and R3: sudo bash deploy/setup_chrony.sh client 172.17.80.170
#   check:        chronyc tracking      (R2 / R3: "System time" below 0.003 s, "Leap status : Normal")
#                 chronyc sources       (R2 / R3: ^* 172.17.80.170)
#
# Without chrony the runtime still works: followers measure their offset to R1 in software at every start
# ("clock ping" in the run's meta file, typically 1-3 ms). chrony is the better time base when it can be installed
# (sudo apt install chrony needs the package cache or internet once).
set -e
MODE="$1"
SERVER="${2:-172.17.80.170}"
NET="${NET:-172.17.80.0/24}"
if ! command -v chronyd >/dev/null 2>&1; then
  echo "installing chrony ..."
  apt-get install -y chrony || { echo "chrony not installable here - the software sync will be used"; exit 1; }
fi
CONF=/etc/chrony/conf.d/platoonx.conf
mkdir -p /etc/chrony/conf.d
grep -q "confdir /etc/chrony/conf.d" /etc/chrony/chrony.conf || echo "confdir /etc/chrony/conf.d" >> /etc/chrony/chrony.conf
if [ "$MODE" = "server" ]; then
  cat > "$CONF" <<EOF
# PLATOON-X: R1 is the lab time reference
local stratum 8
allow $NET
EOF
elif [ "$MODE" = "client" ]; then
  cat > "$CONF" <<EOF
# PLATOON-X: follow R1
server $SERVER iburst prefer minpoll 2 maxpoll 4
makestep 0.1 -1
EOF
else
  echo "usage: sudo bash deploy/setup_chrony.sh server | client <R1-ip>"; exit 2
fi
systemctl disable --now systemd-timesyncd 2>/dev/null || true
systemctl restart chrony || systemctl restart chronyd
sleep 3
chronyc tracking || true
