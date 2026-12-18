#!/usr/bin/env bash
# Build outside the source tree so ROS 2 overlays and other projects stay untouched.
set -eo pipefail
src="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
if [[ ! -r /opt/ros/humble/setup.bash ]]; then
  echo 'ROS 2 Humble is missing. See README.md for installation.' >&2
  exit 1
fi
if [[ -n "${WSL_DISTRO_NAME:-}" ]]; then
  # Avoid slow compiler and library lookups across mounted Windows drives.
  export PATH="$HOME/.local/bin:/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin"
fi
source /opt/ros/humble/setup.bash
key=$(printf '%s' "$src" | sha256sum | cut -c1-12)
ws="${HDU_CRAWLER_WS:-${XDG_CACHE_HOME:-$HOME/.cache}/hdu_crawler_sim/$key}"
mkdir -p "$ws"
cd "$ws"
echo "ROS workspace: $PWD"
colcon build --base-paths "$src" --packages-select hdu_crawler_sim \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
echo "In another Ubuntu terminal, run: source '$PWD/install/setup.bash'"
exec ros2 launch hdu_crawler_sim crawler.launch.py "$@"
