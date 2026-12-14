#!/usr/bin/env bash
# 统一使用仓库内的静态世界，载具演示由 run.py 负责。
set -euo pipefail
here="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
worlds="$here/worlds"
zones='qinglan bench starter lab aerial town skyline airport plant freight woodland fields alpine canal highlands course cave'
case "${1:-}" in
  -h|--help|list)
    printf 'bash scripts/run.sh [地图] [gz sim 参数]\n可用地图：%s\n' "$zones"
    exit 0 ;;
esac
zone=qinglan
if [[ $# -gt 0 && "$1" != -* ]]; then zone="$1"; shift; fi
if [[ ! "$zone" =~ ^[a-z]+$ || " $zones " != *" $zone "* ]]; then
    echo '没有此分区。执行 bash scripts/run.sh list 查看分区名。' >&2
    exit 2
fi

preview="$here/docs/previews/Qinglan_3D.html"
case "$zone" in
    bench) preview="$here/青岚仿真指南.html" ;;
    course|cave|highlands) preview="$here/docs/previews/Terrain_3D.html" ;;
esac
show_preview_path() {
    if [[ -f "$preview" ]]; then
        printf '可在浏览器中离线查看 %s\n' "$preview" >&2
    fi
}
if [[ ! -f "$worlds/$zone.sdf" ]]; then
    printf '缺少 %s。请在仓库根目录执行 python3 workspace.py build。\n' "$worlds/$zone.sdf" >&2
    show_preview_path
    exit 2
fi
if ! command -v gz >/dev/null 2>&1; then
    echo '当前终端找不到 gz，未启动仿真。请加载 Gazebo Harmonic 环境。' >&2
    show_preview_path
    exit 127
fi
cd -- "$worlds"
export GZ_SIM_RESOURCE_PATH="$PWD:$here${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
exec gz sim -r "$@" "$PWD/$zone.sdf"
