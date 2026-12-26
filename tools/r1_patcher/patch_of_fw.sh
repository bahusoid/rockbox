#!/bin/bash
set -euo pipefail

./r1_patcher.sh "${1:-r1.upt}" bootloader.r1 --patch=patch_bt_codecs.sh
