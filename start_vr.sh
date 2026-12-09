#!/usr/bin/env bash
# Inspect the requested entry point before loading any ROS/Python overlay.
set -e
repo_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
scripts="$repo_root/bar_teleop/bar_teleop_vr/scripts"
# Bare launch opens the web console; `./start_vr.sh gui` still opens Tk.
route="$(/usr/bin/python3 -B -I -c '
import runpy, sys
sys.path.insert(0, sys.argv.pop(1))
runpy.run_module("vr_arguments", run_name="__main__")
' "$scripts" "$@")"
case "$route" in
    gui|web|pico|quest|common|check) ;;
    *) printf '%s\n' "$route"; exit 0 ;;   # argparse rendered --help
esac

vr_env=("HOME=$HOME" 'PATH=/usr/local/bin:/usr/bin:/bin' 'PYTHONNOUSERSITE=1')
for name in USER LOGNAME LANG LC_ALL TERM DISPLAY WAYLAND_DISPLAY XAUTHORITY XDG_RUNTIME_DIR \
    DBUS_SESSION_BUS_ADDRESS ROS_DOMAIN_ID ROS_LOCALHOST_ONLY ROS_AUTOMATIC_DISCOVERY_RANGE \
    RMW_IMPLEMENTATION CYCLONEDDS_URI FASTRTPS_DEFAULT_PROFILES_FILE \
    FASTDDS_DEFAULT_PROFILES_FILE ROS_DISCOVERY_SERVER QT_QPA_PLATFORM; do
    if [[ -v "$name" ]]; then vr_env+=("$name=${!name}"); fi
done

with_overlay() {
    /usr/bin/env -i "${vr_env[@]}" /bin/bash --noprofile --norc -c '
        source "$1/env.sh" || exit 1
        shift
        exec "$LITE_VR_PY" "$@"
    ' -- "$scripts" "$@"
}

if [[ "$route" == check ]]; then
    vr_env+=('PYTHONDONTWRITEBYTECODE=1')
    if [[ ! -x "$repo_root/.venv-vr/bin/python" || ! -f "$repo_root/install-vr/setup.bash" ]]; then
        echo '当前工作区尚未构建。运行 ./start_vr.sh 自动安装，或先运行 ./install_vr.sh。' >&2
        exit 1
    fi
    with_overlay "$scripts/vr_launcher.py" "$@"
    exit
fi

device=quest
installer_args=()
check_args=(--headless)
case "$route" in
    gui|web)  device=both; installer_args+=(--with-pico); check_args=() ;;
    pico) device=pico; installer_args+=(--with-pico) ;;
esac
ready() {
    [[ -x "$repo_root/.venv-vr/bin/python" && -f "$repo_root/install-vr/setup.bash" ]] &&
        with_overlay "$scripts/check_env.py" --device "$device" "${check_args[@]}" >/dev/null 2>&1
}
if ! ready; then
    mkdir -p "$repo_root/log-vr/install"
    (
        flock -x 9
        # Another launcher may have completed the installation while we waited.
        if ! ready; then
            echo '正在为当前工作区安装依赖并编译遥操环境。'
            install_env=()
            for name in http_proxy https_proxy all_proxy no_proxy HTTP_PROXY HTTPS_PROXY \
                ALL_PROXY NO_PROXY PIP_INDEX_URL PIP_EXTRA_INDEX_URL PIP_CERT \
                REQUESTS_CA_BUNDLE SSL_CERT_FILE CURL_CA_BUNDLE; do
                if [[ -v "$name" ]]; then install_env+=("$name=${!name}"); fi
            done
            /usr/bin/env -i "${vr_env[@]}" "${install_env[@]}" "$repo_root/install_vr.sh" "${installer_args[@]}"
        fi
    ) 9>"$repo_root/log-vr/install/startup.lock"
fi

mkdir -p "$repo_root/log-vr/launcher/ros"
vr_env+=("ROS_LOG_DIR=$repo_root/log-vr/launcher/ros")
exec /usr/bin/env -i "${vr_env[@]}" /bin/bash --noprofile --norc -c '
    source "$1/env.sh" || exit 1
    exec "$LITE_VR_PY" "$1/vr_launcher.py" "${@:2}"
' -- "$scripts" "$@"
