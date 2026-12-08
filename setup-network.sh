#!/usr/bin/env bash
# switch ubuntu server from systemd-networkd to NetworkManager (run once, keep ethernet plugged in)

if [[ $EUID -ne 0 ]]; then
	exec sudo "$0" "$@"
fi

if ! nmcli -t -f TYPE connection show | grep -q "802-11-wireless"; then
	echo "no saved wifi network yet - run: sudo pi-wifi add <ssid> first"
	exit 1
fi

echo "network: {config: disabled}" > /etc/cloud/cloud.cfg.d/99-disable-network-config.cfg

mkdir -p /etc/netplan/old
mv /etc/netplan/*.yaml /etc/netplan/old/ 2> /dev/null

cat > /etc/netplan/01-network-manager.yaml << 'EOF'
network:
  version: 2
  renderer: NetworkManager
EOF

chmod 600 /etc/netplan/01-network-manager.yaml
systemctl mask systemd-networkd-wait-online.service

if ! netplan generate; then
	echo "netplan check failed, restoring the old config"
	rm /etc/netplan/01-network-manager.yaml
	mv /etc/netplan/old/*.yaml /etc/netplan/
	exit 1
fi

read -rp "networking switched. reboot now? [y/N] " answer

if [[ "$answer" == "y" ]]; then
	reboot
fi
