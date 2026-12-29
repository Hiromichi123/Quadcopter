#!/usr/bin/env bash
# Install an application-only SSH identity. Normal admin logins stay separate.
set -euo pipefail
umask 077
cd -P "$(dirname "$0")"
dir="$HOME/.config/quad-workbench"
mkdir -p "$dir"
user=${1:-jetson}
host=${2:-192.168.1.50}
[[ $user =~ ^[a-z_][a-z0-9_-]*$ && $host =~ ^[a-zA-Z0-9][a-zA-Z0-9.-]*$ ]] || exit 2
if [[ ! -e "$dir/agx" ]]; then
    ssh-keygen -q -t ed25519 -N '' -C quad-workbench -f "$dir/agx"
fi
ssh_args=(-F /dev/null -o "UserKnownHostsFile=$dir/known_hosts" -o StrictHostKeyChecking=ask)
if [[ -n ${EDGE_CONTROL:-} ]]; then ssh_args+=(-S "$EDGE_CONTROL"); fi
{
    printf '%s\n' 'restrict,command="/usr/bin/python3 -Bu $HOME/ros2/quadcopter/support/optional/edge_h25/workbench_agent.py" '"$(cat "$dir/agx.pub")"
    cat ../../edge_h25/workbench_agent.py
} | ssh -T "${ssh_args[@]}" "$user@$host" '
    set -eu
    umask 077
    cd ~/ros2/quadcopter/support/optional/edge_h25
    test -s monitor.py
    IFS= read -r entry
    peer=$(mktemp .workbench.XXXXXX)
    cat > "$peer"
    test -s "$peer"
    python3 -c "import ast,sys; ast.parse(open(sys.argv[1]).read())" "$peer"
    mv "$peer" workbench_agent.py
    mkdir -p ~/.ssh
    touch ~/.ssh/authorized_keys
    grep -qxF "$entry" ~/.ssh/authorized_keys || printf "\n%s\n" "$entry" >> ~/.ssh/authorized_keys
'
cat > "$dir/ssh_config" <<EOF
Host quad-agx
    HostName $host
    User $user
    IdentityFile ~/.config/quad-workbench/agx
    UserKnownHostsFile ~/.config/quad-workbench/known_hosts
    StrictHostKeyChecking yes
    BatchMode yes
    IdentitiesOnly yes
    ClearAllForwardings yes
    ConnectTimeout 4
    ServerAliveInterval 3
    ServerAliveCountMax 2
EOF
ssh -F "$dir/ssh_config" -T quad-agx status | python3 -c 'import json,sys; s=json.load(sys.stdin); print(s["device"],s["host"],s["units"])'
