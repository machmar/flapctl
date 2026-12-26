#!/bin/sh
cd "$(dirname "$0")"
until sh build.sh flash >/dev/null 2>&1; do echo "waiting for UPDI"; sleep 1; done
echo FLASHED
exec py -3 -u tickprobe.py
