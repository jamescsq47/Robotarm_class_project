#!/bin/sh
set -eu
cd "$(dirname "$0")"
export PYTHONPATH="$PWD/deps:$HOME/vision/owlvit/packages${PYTHONPATH:+:$PYTHONPATH}"
if ! python3 -c 'import serial' 2>/dev/null; then
    export PYTHONPATH="$PWD/pyserial-3.5-py2.py3-none-any.whl:$PYTHONPATH"
fi
python3 -c 'import cv2, numpy, serial'
exec python3 track_red_box.py "$@"
