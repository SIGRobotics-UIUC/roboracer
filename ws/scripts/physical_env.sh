#!/bin/bash

WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

exec env -i \
    HOME="$HOME" \
    USER="$USER" \
    TERM="${TERM:-xterm-256color}" \
    TMUX="${TMUX:-}" \
    TMUX_PANE="${TMUX_PANE:-}" \
    PATH="$HOME/.local/bin:/usr/local/bin:/usr/bin:/bin" \
    WS_DIR="$WS_DIR" \
    bash --noprofile --rcfile <(cat <<'EOF'
source /opt/ros/humble/setup.bash
source "$WS_DIR/install/setup.bash"

cd "$WS_DIR"

PS1='\[\e[32m\](physical)\[\e[0m\] \u@\h:\w\$ '
EOF
) -i
