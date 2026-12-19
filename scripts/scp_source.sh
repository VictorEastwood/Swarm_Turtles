#!/usr/bin/env bash
# Copy the current workspace sources, including changes not yet committed to Git.
set -euo pipefail

usage() {
    echo "用法: $0 [-P SSH端口] 用户名@主机 [用户名@主机 ...]"
    echo "每台小车的目标目录为 ~/Swarm_Turtles，也可使用 SSH 配置中的主机别名。"
}

scp_options=(-r)
while getopts ':P:h' opt; do
    case "$opt" in
        P) scp_options+=(-P "$OPTARG") ;;
        h) usage; exit 0 ;;
        *) usage >&2; exit 2 ;;
    esac
done
shift "$((OPTIND - 1))"
if (( $# == 0 )); then
    usage >&2
    exit 2
fi
for target in "$@"; do
    if [[ -z $target || $target == -* || $target == *[/:[:space:]]* ]]; then
        echo "目标只需填写 用户名@主机 或 SSH 别名，请勿附加路径: $target" >&2
        exit 2
    fi
done

cd "$(dirname "${BASH_SOURCE[0]}")/.."
# scp has no exclude option. Prepare one filtered copy for all destinations.
stage=$(mktemp -d)
trap 'rm -rf -- "$stage"' EXIT
mkdir "$stage/Swarm_Turtles"
tar --exclude-vcs --exclude='__pycache__' --exclude='*.pyc' --exclude='.pytest_cache' \
    --exclude=build --exclude=install --exclude=log --exclude='.vscode' \
    -cf - src scripts docs README.md | tar -xf - -C "$stage/Swarm_Turtles"

status=0
for target in "$@"; do
    echo "正在复制到 $target:~/Swarm_Turtles/"
    if scp "${scp_options[@]}" "$stage/Swarm_Turtles" "$target:./"; then
        echo "[$target] 复制完成"
    else
        echo "[$target] 复制失败" >&2
        status=1
    fi
done
exit "$status"
