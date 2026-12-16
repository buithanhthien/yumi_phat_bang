#!/usr/bin/env bash
set -e

PROJECT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
LOG_DIR="${XDG_STATE_HOME:-${HOME}/.local/state}/yumi"
mkdir -p "$LOG_DIR"

source "$PROJECT/setup_yumi.bash"

if [ -f "$PROJECT/venv/bin/activate" ]; then
    source "$PROJECT/venv/bin/activate"
fi

cd "$PROJECT/robot_ui"

exec python3 startup_layout.py \
    >> "$LOG_DIR/yumi_startup.log" \
    2>&1
