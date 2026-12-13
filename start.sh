#!/usr/bin/env bash
# Start the QR + YOLO26 gripper vision app.
# Creates .venv and installs requirements on first run (or when requirements.txt changes).
set -euo pipefail

cd "$(dirname "$0")"

VENV_DIR=".venv"
REQ_FILE="requirements.txt"
STAMP="$VENV_DIR/.requirements.sha"

# Pick a Python 3 interpreter (prefer 3.11 as recommended by the README).
PY=""
for candidate in python3.11 python3.12 python3; do
    if command -v "$candidate" >/dev/null 2>&1; then
        PY="$candidate"
        break
    fi
done
if [ -z "$PY" ]; then
    echo "error: Python 3 not found. Install Python 3.11 and try again." >&2
    exit 1
fi

if [ ! -x "$VENV_DIR/bin/python" ]; then
    echo "Creating virtual environment with $PY ..."
    "$PY" -m venv "$VENV_DIR"
fi

PYTHON="$VENV_DIR/bin/python"
REQ_HASH="$(shasum -a 256 "$REQ_FILE" | awk '{print $1}')"

if [ ! -f "$STAMP" ] || [ "$(cat "$STAMP")" != "$REQ_HASH" ]; then
    echo "Installing requirements ..."
    "$PYTHON" -m pip install --upgrade pip
    "$PYTHON" -m pip install -r "$REQ_FILE"
    echo "$REQ_HASH" > "$STAMP"
fi

# Run in dry-run mode by default (see config/settings.py).
exec "$PYTHON" main.py "$@"
