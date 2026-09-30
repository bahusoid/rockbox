#!/bin/bash

# Exit if no path argument is provided
if [ -z "$1" ]; then
  echo "Usage: $0 <base_directory_path>"
  exit 1
fi

# Remove trailing slash from base path if it exists to prevent double slashes
BASE_PATH="${1%/}"

# List of paths starting with /
FILES=(
  "/usr/bin/bt_init"
  "/usr/bin/bt_resume"
)

# Strings for replacement
SEARCH="/usr/bin/bluealsa -p a2dp-source"
REPLACE="/usr/bin/bluealsa -p a2dp-source -c aptX -c aptX-HD -c LDAC --ldac-abr --sbc-quality=xq"

for FILE_PATH in "${FILES[@]}"; do
  # Remove leading slash from FILE_PATH (${FILE_PATH#/}) and safely concatenate
  FULL_PATH="$BASE_PATH/${FILE_PATH#/}"

  if [ -f "$FULL_PATH" ]; then
    # Perform in-place replacement using sed
    sed -i "s|$SEARCH|$REPLACE|g" "$FULL_PATH"
    # Disable the adapter power-off command in bt_resume if it is uncommented
    if [ "$FILE_PATH" = "/usr/bin/bt_resume" ]; then
      sed -i 's|^[[:space:]]*bt-adapter --set "Powered" "Off"[[:space:]]*$|# bt-adapter --set "Powered" "Off"|' "$FULL_PATH"
    fi
    echo "Updated: $FULL_PATH"
  else
    echo "Skipped (not found): $FULL_PATH"
  fi
done