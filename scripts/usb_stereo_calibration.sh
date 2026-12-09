#!/usr/bin/env bash
set -eo pipefail
for key in GTK_PATH GTK_EXE_PREFIX GTK_IM_MODULE_FILE GIO_MODULE_DIR GSETTINGS_SCHEMA_DIR; do
  if [[ "${!key:-}" == *"/snap/"* ]]; then unset "$key"; fi
done
if [[ -n "${DISPLAY:-}" ]]; then export QT_QPA_PLATFORM="${QT_QPA_PLATFORM:-xcb}"; fi
script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "$script_dir/../../../setup/lyrical_env.bash"
exec ros2 run uwa_cell_calibration usb_stereo_calibration "$@"
