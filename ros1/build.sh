#!/usr/bin/env bash
# 从独立 catkin 工作区只编译 ros1/，不要把含 ament package.xml 的工程根目录作为包。
set -eo pipefail
here="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
ws="${QINGLAN_CATKIN_WS:-$HOME/qinglan_noetic_ws}"
if [[ ! -f /opt/ros/noetic/setup.bash ]]; then
  echo "未找到 /opt/ros/noetic/setup.bash，请先安装 ROS Noetic。" >&2
  exit 1
fi
if [[ -n ${ROS_DISTRO:-} && $ROS_DISTRO != noetic ]]; then
  echo "请在未加载其他 ROS 版本的新终端运行。" >&2
  exit 1
fi
source /opt/ros/noetic/setup.bash
/usr/bin/python3 -c 'import rospy, numpy, tomli, tf2_ros' || {
  echo "请按 docs/ROS1.md 安装依赖，包括 /usr/bin/python3 -m pip install --user tomli==2.0.1" >&2
  exit 1
}
mkdir -p "$ws/src"
ws="$(cd "$ws" && pwd -P)"
target="$ws/src/qinglan_classic"
if [[ -e "$target" || -L "$target" ]]; then
  if [[ "$(readlink -f -- "$target")" != "$here" ]]; then
    echo "已有其他同名包，保留现有内容。请设置 QINGLAN_CATKIN_WS 选择另一个独立目录。" >&2
    exit 1
  fi
else
  ln -s "$here" "$target"
fi
cd "$ws"
catkin_make -j"${QINGLAN_JOBS:-2}" -DPYTHON_EXECUTABLE=/usr/bin/python3 -DCMAKE_BUILD_TYPE=Release
for plugin in qinglan_drive qinglan_ray; do
  test -s "$ws/devel/lib/lib${plugin}.so"
done
printf '编译完成。请在当前终端执行 source %q\n' "$ws/devel/setup.bash"
