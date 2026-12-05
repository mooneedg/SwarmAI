#!/usr/bin/env sh
set -eu
cd "$(dirname "$0")"
if [ ! -x .venv/bin/python ]; then
  printf '%s\n' 'Create .venv and install dependencies first. See README.md.' >&2
  exit 1
fi
exec .venv/bin/python -m backend.portable_launcher "$@"
