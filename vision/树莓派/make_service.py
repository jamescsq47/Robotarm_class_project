"""Generate a service for the active Pi interpreter. Does not install anything."""
import argparse
import os
from pathlib import Path
import pwd
import re
import sys

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--debug-usb", help="Optional separate /dev/ttyUSB0 or /dev/ttyGS0")
parser.add_argument("--center", type=float, default=0)
parser.add_argument("--hfov", type=float, default=48)
parser.add_argument("--flip", action="store_true")
args = parser.parse_args()
if os.getuid() == 0:
    parser.error("Run as the normal camera user, without sudo")
user = pwd.getpwuid(os.getuid()).pw_name
folder = Path(__file__).resolve().parent
if not (folder / "track_red_box.py").is_file():
    parser.error("Unpack the complete mission-pi folder first")
for value in (user, str(folder), sys.executable):
    if not re.fullmatch(r"[\w./@-]+", value):
        parser.error("Use paths without spaces or special characters")
if not -.5 <= args.center <= .5 or not 10 <= args.hfov <= 110:
    parser.error("Invalid camera parameters")
extra = f" --center {args.center} --hfov {args.hfov}"
if args.flip:
    extra += " --flip"
if args.debug_usb:
    if not re.fullmatch(r"/dev/tty(USB|ACM|GS)\d+", args.debug_usb):
        parser.error("Use a separate debug serial device")
    extra += " --debug-usb " + args.debug_usb
print(f"""[Unit]
Description=Red box camera for STM32
After=local-fs.target
StartLimitIntervalSec=0

[Service]
User={user}
WorkingDirectory={folder}
ExecStart={sys.executable} -u track_red_box.py --mission --uart /dev/serial0 --quiet --preview 8765{extra}
Restart=on-failure
RestartSec=5
NoNewPrivileges=yes

[Install]
WantedBy=multi-user.target""")
