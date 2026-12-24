#!/bin/bash
# AGV-QR-Guard v3.6 研发封闭场 / 生产双模版：先验包与原服务状态，变更前留档，失败时恢复。
# 默认保留本机已有的 web_control_profile.json 与 map_push_policy.json；
# 传 --rd-closed 安装研发封闭空旷场预设配置；传 --replace-profile / --replace-policy 覆盖为严格生产配置。
# 成功安装会把旧的 ENABLE_RD_AUTO_RECOVER 热开关重命名为 .disabled.*，默认不启用自动脱困。
set -euo pipefail
export PATH=/usr/sbin:/usr/bin:/sbin:/bin
unset CDPATH
umask 022
die() { echo "安装中止：$*" >&2; exit 1; }
(( EUID == 0 )) || die "需要 root"
replace_profile=0
replace_policy=0
rd_closed=0
for arg in "$@"; do
    case $arg in
        --replace-profile) replace_profile=1 ;;
        --replace-policy) replace_policy=1 ;;
        --rd-closed) rd_closed=1; replace_profile=1; replace_policy=1 ;;
        *) die "未知参数: $arg（仅支持 --rd-closed / --replace-profile / --replace-policy）" ;;
    esac
done
exec 9>>/run/agv-qr-recover.lock
flock -n 9 || die "安装或脱困正在运行"
exec 8>>/run/agv-qr-restart.lock
flock -n 8 || die "安全重启正在运行"

src=$(cd -P -- "$(dirname -- "$0")" && pwd)
base=/opt/agv-qr-guard
dst=$base/tools
units=/etc/systemd/system
home=/root
samples=/var/lib/agv-qr-guard/samples
enable_flag=$samples/ENABLE_RD_AUTO_RECOVER
tools=(agv_common.py qr_status.py qr_safe_restart.py qr_calibrate.py qr_map_push.py
       qr_safe_recover.py qr_alert_watch.py qr_collector.py qr_camera.py qr_speed_map.py
       qr_ai_gate.py qr_ai_approve.py qr_task_ctrl.py)
new=(agv-qr-collector.service agv-qr-alert.service)
old=agv-qr-legacy-xy.service
profile=web_control_profile.json
policy=map_push_policy.json
profile_src=$profile
policy_src=$policy
if (( rd_closed )); then
    profile_src=web_control_profile.rd_closed.json
    policy_src=map_push_policy.rd_closed.json
fi
trusted() { [[ ! -L $1 && $(stat -c %u:%g:%a "$1") =~ ^0:[0-9]+:[0-7][0145][0145]$ ]]; }
# 目标目录允许 root 组写（本机 /opt、/etc 为 775 root:root），仍拒绝其他用户写。
trusted_dir() { [[ ! -L $1 && $(stat -c %u:%g:%a "$1") =~ ^0:0:[0-7][0-7][0145]$ ]]; }
for dir in "$src" /opt "$base" "$dst" /etc /etc/systemd "$units" "$home" /var/lib /var/lib/agv-qr-guard "$samples"; do
    [[ ! -e $dir && ! -L $dir ]] || { [[ -d $dir ]] && trusted_dir "$dir"; } || die "目录不安全 $dir"
done
[[ ! $src -ef $dst ]] || die "请从单独的部署目录运行"
declare -A files modes
changes=()
for f in "${tools[@]}" "${new[@]}"; do
    [[ -f $src/$f ]] && trusted "$src/$f" || die "源文件缺失或权限不安全 $f"
    target=$dst/$f; mode=644
    [[ $f != *.service ]] || target=$units/$f
    [[ $f != *.py ]] || mode=755
    [[ ! -L $target && ( ! -e $target || -f $target ) ]] || die "目标不是普通文件 $target"
    files[$target]=$src/$f; modes[$target]=$mode
    if [[ ! -f $target || $(stat -c %u:%g:%a "$target") != 0:0:$mode ]] || ! cmp -s "$src/$f" "$target"; then
        changes+=("$target")
    fi
done
# 配置按“不覆盖已核验配置”处理：只有目标不存在、或显式 --replace-profile/--rd-closed 才安装随包文件。
[[ -f $src/$profile_src ]] && trusted "$src/$profile_src" || die "源文件缺失或权限不安全 $profile_src"
profile_target=$dst/$profile
[[ ! -L $profile_target && ( ! -e $profile_target || -f $profile_target ) ]] || die "目标不是普通文件 $profile_target"
files[$profile_target]=$src/$profile_src
modes[$profile_target]=644
if [[ ! -f $profile_target || $(stat -c %u:%g:%a "$profile_target") != 0:0:644 ]] || ! cmp -s "$src/$profile_src" "$profile_target"; then
    if [[ ! -e $profile_target || $replace_profile -eq 1 ]]; then
        changes+=("$profile_target")
    else
        echo "保留现有配置 $profile_target（与随包不同，未覆盖；确认匹配本车后再加 --replace-profile）"
    fi
fi
# 固定禁改名单同样按“不覆盖本机人工维护版本”处理。
[[ -f $src/$policy_src ]] && trusted "$src/$policy_src" || die "源文件缺失或权限不安全 $policy_src"
policy_target=$dst/$policy
[[ ! -L $policy_target && ( ! -e $policy_target || -f $policy_target ) ]] || die "目标不是普通文件 $policy_target"
files[$policy_target]=$src/$policy_src
modes[$policy_target]=644
if [[ ! -f $policy_target || $(stat -c %u:%g:%a "$policy_target") != 0:0:644 ]] || ! cmp -s "$src/$policy_src" "$policy_target"; then
    if [[ ! -e $policy_target || $replace_policy -eq 1 ]]; then
        changes+=("$policy_target")
    else
        echo "保留现有固定禁改名单 $policy_target（与随包不同，未覆盖；确认后再加 --replace-policy）"
    fi
fi
# 不执行待安装模块，不生成缓存。与两个 unit 使用同一解释器。
(cd "$src" && /usr/bin/python3 -IB -c '
import json, pathlib, sys
if sys.version_info < (3, 8): sys.exit("需要 Python 3.8+")
profile_f, policy_f = sys.argv[1], sys.argv[2]
for f in sys.argv[3:]: compile(pathlib.Path(f).read_bytes(), f, "exec")
if json.loads(pathlib.Path(profile_f).read_bytes())["velocity_cmd"]["transport"] != "keys":
    sys.exit("控制协议不匹配")
policy = json.loads(pathlib.Path(policy_f).read_bytes())
if not isinstance(policy.get("protected_tags"), list):
    sys.exit("固定禁改名单不匹配")
if not isinstance((policy.get("speed_test") or {}).get("stage_policy"), dict):
    sys.exit("分级速度策略 stage_policy 缺失")
' "$profile_src" "$policy_src" "${tools[@]}")

# 仅归档已知旧工具，保留无关脚本、配置和 param_backups。
for dir in "$dst" "$home"; do
    for f in "$dir"/{qr_*.py,qr_*.sh,corridor_*.py,apply_y_*.py,blind_seek.py,nudge_lateral.py,show_status.sh,loc_state.sh,agv-qr-*.service}; do
        [[ -z ${files[$f]:-} && ( -e $f || -L $f ) ]] || continue
        [[ -f $f && ! -L $f ]] || die "旧工具不是普通文件 $f"
        changes+=("$f")
    done
done

# 区分缺失与总线故障。拒绝强行改变 masked、临时启用或过渡中的 unit。
active=() enable=() disable=() reconcile=0
for u in "${new[@]}" "$old"; do
    state=$(systemctl show "$u" -p LoadState -p ActiveState -p UnitFileState) ||
        [[ $state == *LoadState=not-found* ]] || die "无法读取 $u"
    if [[ $state == *LoadState=not-found* ]]; then
        [[ $state != *ActiveState=* || $state == *ActiveState=inactive* ]] || die "$u 文件已移除但服务状态异常"
        [[ $u == "$old" ]] || enable+=("$u")
        continue
    fi
    [[ $state == *LoadState=loaded* ]] || die "$u 加载异常"
    case $state$'\n' in
        *UnitFileState=enabled$'\n'*) [[ $u != "$old" ]] || disable+=("$u") ;;
        *UnitFileState=disabled$'\n'*) [[ $u == "$old" ]] || enable+=("$u") ;;
        *) die "$u 启用状态不支持" ;;
    esac
    case $state in
        *ActiveState=active*) active+=("$u"); [[ $u != "$old" ]] || reconcile=1 ;;
        *ActiveState=inactive*) [[ $u == "$old" ]] || reconcile=1 ;;
        *) die "$u 运行状态异常或正在切换" ;;
    esac
done
mkdir -p "$dst" "$samples" /var/lib/agv-qr-guard/work
flag_change=0
if [[ -e $enable_flag || -L $enable_flag ]]; then
    [[ -f $enable_flag && ! -L $enable_flag ]] || die "自动脱困热开关不是普通文件 $enable_flag"
    flag_change=1
fi
if (( ! (${#changes[@]} + ${#enable[@]} + ${#disable[@]} + reconcile + flag_change) )); then
    echo "v3.6 已部署，服务正常，无需变更"; exit 0
fi
archive=
for f in "${changes[@]}"; do
    [[ -f $f ]] || continue
    [[ -n $archive ]] || archive=$(mktemp -d "$base/tools_archive_XXXXXXXX")
    mkdir -p "$archive${f%/*}"
    cp -a -- "$f" "$archive$f"
done

applied=() temp= starting=0 switching=0 disabled_flag=
rollback() {
    local rc=$? failed=0
    trap - EXIT HUP INT TERM
    set +e
    echo "部署失败，正在回滚。原文件归档 ${archive:-无}" >&2
    if (( starting )); then systemctl stop "${new[@]}" || failed=1; fi
    if (( switching )); then
        if (( ${#enable[@]} )); then systemctl disable "${enable[@]}" || failed=1; fi
        if (( ${#disable[@]} )); then systemctl enable "${disable[@]}" || failed=1; fi
    fi
    [[ -z $temp ]] || rm -f -- "$temp" || failed=1
    for f in "${applied[@]}"; do
        if [[ -n $archive && -f $archive$f ]]; then
            cp -a --remove-destination -- "$archive$f" "$f" || failed=1
        else
            rm -f -- "$f" || failed=1
        fi
    done
    if [[ -n ${disabled_flag:-} && -f $disabled_flag ]]; then
        if [[ -e $enable_flag || -L $enable_flag ]]; then
            echo "回滚时原热开关路径已被占用，保留禁用副本 $disabled_flag" >&2
            failed=1
        else
            mv -- "$disabled_flag" "$enable_flag" || failed=1
        fi
    fi
    systemctl daemon-reload || failed=1
    if (( ${#active[@]} )); then systemctl start "${active[@]}" || failed=1; fi
    (( ! failed )) || echo "回滚未全部成功，请人工核查文件和服务" >&2
    exit "$rc"
}
trap rollback EXIT
trap 'exit 1' HUP INT TERM
if (( ${#active[@]} )); then systemctl stop "${active[@]}"; fi
for f in "${changes[@]}"; do
    if [[ -n ${files[$f]:-} ]]; then
        temp=$(mktemp "$f.XXXXXXXX")
        install -o 0 -g 0 -m "${modes[$f]}" "${files[$f]}" "$temp"
        applied+=("$f")
        mv -fT -- "$temp" "$f"
        temp=
    else
        applied+=("$f")
        rm -- "$f"
    fi
done
if (( flag_change )); then
    disabled_flag="$enable_flag.disabled.$(date +%Y%m%d-%H%M%S).$$"
    mv -- "$enable_flag" "$disabled_flag"
    echo "已关闭旧自动脱困热开关（原文件保留为 $disabled_flag）"
fi
systemctl daemon-reload
switching=1
if (( ${#disable[@]} )); then systemctl disable "${disable[@]}"; fi
if (( ${#enable[@]} )); then systemctl enable "${enable[@]}"; fi
starting=1
systemctl start "${new[@]}"
sleep 1
for u in "${new[@]}"; do
    systemctl is-active --quiet "$u"
    systemctl is-enabled --quiet "$u"
done
trap - EXIT HUP INT TERM
echo "v3.6 部署完成（模式: $( (( rd_closed )) && echo '研发封闭空旷场 rd_closed' || echo '严格生产模式' )）。原文件归档 ${archive:-无}。体检请运行 python3 $dst/qr_status.py；看告警请运行 python3 $dst/qr_alert_watch.py --status --tail 20"
