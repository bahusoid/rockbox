#!/bin/bash
set -euo pipefail

./r1_patcher.sh "${1:-r1_sonix.upt}" bootloader.r1 --startup-script=/usr/bin/sonix_player.sh --patch=patch_bt_codecs.sh
# ./r1_patcher.sh --inject-app bootloader.r1 --startup-script=/usr/bin/sonix_player.sh --patch=patch_bt_codecs.sh
