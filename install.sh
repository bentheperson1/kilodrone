#!/usr/bin/env bash
# install kilodrone tools: networkmanager + the pi-wifi command (symlinked so git tracks edits)

repo_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

sudo apt-get install -y network-manager

chmod +x "$repo_dir/bin/pi-wifi"
sudo ln -sf "$repo_dir/bin/pi-wifi" /usr/local/bin/pi-wifi

echo "installed pi-wifi -> $repo_dir/bin/pi-wifi"
