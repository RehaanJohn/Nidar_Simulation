#!/usr/bin/env bash
# A Snap-hosted terminal can inject GTK modules linked to a different glibc.
set -e
unset GTK_PATH GTK_EXE_PREFIX GTK_IM_MODULE_FILE GIO_MODULE_DIR GDK_PIXBUF_MODULE_FILE GDK_PIXBUF_MODULEDIR LOCPATH
if [[ -n "${XDG_DATA_DIRS_VSCODE_SNAP_ORIG:-}" ]]; then
  export XDG_DATA_DIRS="$XDG_DATA_DIRS_VSCODE_SNAP_ORIG"
fi
source /opt/ros/humble/setup.bash
exec ros2 run rqt_image_view rqt_image_view /airmouse/camera/image
