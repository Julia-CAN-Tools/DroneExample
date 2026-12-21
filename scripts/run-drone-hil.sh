#!/usr/bin/env bash
#
# Run DronePlantHIL and DroneControllerHIL as a virtual-CAN closed loop.
#
# This launcher never creates or reconfigures CAN interfaces. It only runs when
# vcan0 and vcan2 already exist, are UP, and are verified as kernel vcan devices.

set -Eeuo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
DRONE_DIR="$(cd -- "$SCRIPT_DIR/.." && pwd)"
PLANT_DIR="$DRONE_DIR/DronePlantHIL.jl"
CONTROLLER_DIR="$DRONE_DIR/DroneControllerHIL.jl"
UI_DIR="$PLANT_DIR/bonitoapp"
PLANT_ENTRYPOINT="$PLANT_DIR/examples/run.jl"
CONTROLLER_ENTRYPOINT="$CONTROLLER_DIR/examples/run.jl"
UI_ENTRYPOINT="$UI_DIR/app.jl"
JULIA_BIN="${JULIA_BIN:-julia}"

PLANT_PID=""
CONTROLLER_PID=""
UI_PID=""
SHUTTING_DOWN=0

usage() {
    cat <<'EOF'
Usage: run-drone-hil.sh [--check]

Run DronePlantHIL, DroneControllerHIL, and the Bonito dashboard together using:
  vcan0  controller thrust -> plant
  vcan2  plant state -> controller
  http://localhost:8070  Drone HIL dashboard

Options:
  --check  Validate prerequisites without stopping or launching any process.
  -h, --help
           Show this help.

Press Ctrl+C to stop the dashboard and both runtimes.
EOF
}

die() {
    printf 'ERROR: %s\n' "$*" >&2
    exit 1
}

require_command() {
    command -v "$1" >/dev/null 2>&1 ||
        die "required command not found: $1"
}

verify_vcan() {
    local interface="$1"
    local details
    local first_line
    local flags

    if ! details="$(ip -details link show dev "$interface" 2>/dev/null)"; then
        die "$interface does not exist. Create and bring up the virtual interfaces manually before running this launcher."
    fi

    if ! grep -Eq '^[[:space:]]+vcan([[:space:]]|$)' <<<"$details"; then
        die "$interface is not a kernel vcan device; refusing to start a transmitting runtime."
    fi

    first_line="${details%%$'\n'*}"
    flags="${first_line#*<}"
    flags="${flags%%>*}"
    case ",$flags," in
        *,UP,*) ;;
        *) die "$interface exists but is not UP." ;;
    esac
}

verify_port_free() {
    local port="$1"
    local listeners

    listeners="$(ss -H -ltn "sport = :$port")"
    [[ -z "$listeners" ]] ||
        die "TCP port $port is already in use; stop its owner before launching the drone loop."
}

port_is_listening() {
    local port="$1"
    local listeners

    listeners="$(ss -H -ltn "sport = :$port")"
    [[ -n "$listeners" ]]
}

is_running() {
    local pid="$1"
    [[ -n "$pid" ]] && kill -0 "$pid" 2>/dev/null
}

wait_for_service() {
    local name="$1"
    local pid="$2"
    local attempts="$3"
    shift 3
    local attempt
    local port
    local ready

    for ((attempt = 0; attempt < attempts; attempt++)); do
        is_running "$pid" ||
            die "$name exited before becoming ready."

        ready=1
        for port in "$@"; do
            port_is_listening "$port" || ready=0
        done
        ((ready)) && return 0
        sleep 0.1
    done

    die "$name did not become ready within $((attempts / 10)) seconds."
}

wait_for_exit() {
    local pid="$1"
    local attempts="${2:-100}"
    local attempt

    for ((attempt = 0; attempt < attempts; attempt++)); do
        is_running "$pid" || return 0
        sleep 0.1
    done
    return 1
}

stop_runtime() {
    local name="$1"
    local pid="$2"

    is_running "$pid" || return

    kill -INT "$pid" 2>/dev/null || true
    if ! wait_for_exit "$pid" 100; then
        printf '%s PID %s did not stop after SIGINT; sending SIGTERM.\n' "$name" "$pid" >&2
        kill -TERM "$pid" 2>/dev/null || true
    fi

    if is_running "$pid" && ! wait_for_exit "$pid" 20; then
        printf '%s PID %s did not stop after SIGTERM; sending SIGKILL.\n' "$name" "$pid" >&2
        kill -KILL "$pid" 2>/dev/null || true
    fi

    wait "$pid" 2>/dev/null || true
}

stop_ui_process() {
    local pid="$1"

    is_running "$pid" || return

    # The dashboard owns no control output. Terminate it directly so a Bonito
    # reader task cannot consume SIGINT and delay coordinated HIL shutdown.
    kill -KILL "$pid" 2>/dev/null || true
    wait "$pid" 2>/dev/null || true
}

port_listener_pids() {
    local port="$1"
    local line
    local remainder

    while IFS= read -r line; do
        remainder="$line"
        while [[ "$remainder" =~ pid=([0-9]+) ]]; do
            printf '%s\n' "${BASH_REMATCH[1]}"
            remainder="${remainder#*pid=${BASH_REMATCH[1]}}"
        done
    done < <(ss -H -ltnp "sport = :$port")
}

managed_process_kind() {
    local pid="$1"
    local command_line
    local process_cwd
    local process_info

    [[ -r "/proc/$pid/cmdline" ]] || return 1
    command_line="$(tr '\0' ' ' <"/proc/$pid/cmdline")"
    process_cwd="$(readlink -f "/proc/$pid/cwd" 2>/dev/null || true)"
    process_info="$command_line $process_cwd"

    if [[ "$process_info" == *"$CONTROLLER_DIR"* ]]; then
        printf 'controller\n'
    elif [[ "$process_info" == *"$UI_DIR"* ]]; then
        printf 'ui\n'
    elif [[ "$process_info" == *"$PLANT_DIR"* ]]; then
        printf 'plant\n'
    else
        return 1
    fi
}

launcher_ancestor() {
    local pid="$1"
    local current="$pid"
    local parent
    local command_line
    local depth

    for ((depth = 0; depth < 8; depth++)); do
        [[ -r "/proc/$current/status" ]] || return 1
        parent="$(awk '/^PPid:/ { print $2 }' "/proc/$current/status")"
        [[ -n "$parent" && "$parent" -gt 1 ]] || return 1
        [[ -r "/proc/$parent/cmdline" ]] || return 1
        command_line="$(tr '\0' ' ' <"/proc/$parent/cmdline")"
        if [[ "$command_line" == *"run-drone-hil.sh"* ]]; then
            printf '%s\n' "$parent"
            return 0
        fi
        current="$parent"
    done
    return 1
}

all_ports_free() {
    local port

    for port in "$@"; do
        port_is_listening "$port" && return 1
    done
    return 0
}

release_managed_ports() {
    local ports=("$@")
    local port
    local pid
    local kind
    local launcher
    local attempt
    local found_owner
    declare -A owners=()
    declare -A owner_ports=()
    declare -A owner_kinds=()
    declare -A owner_launchers=()
    declare -A launchers=()

    for port in "${ports[@]}"; do
        found_owner=0
        while IFS= read -r pid; do
            [[ -n "$pid" ]] || continue
            found_owner=1
            owners["$pid"]=1
            owner_ports["$pid"]="${owner_ports[$pid]-} $port"
        done < <(port_listener_pids "$port" | sort -u)
        if port_is_listening "$port" && ((found_owner == 0)); then
            die "TCP port $port is in use, but its owner PID is unavailable; refusing to kill an unknown service."
        fi
    done

    ((${#owners[@]} > 0)) || return 0

    # Validate every owner before stopping anything so unrelated services are
    # never partially affected by cleanup of a previous drone run.
    for pid in "${!owners[@]}"; do
        if ! kind="$(managed_process_kind "$pid")"; then
            die "TCP port(s)${owner_ports[$pid]} are owned by unrelated PID $pid; stop that process manually."
        fi
        owner_kinds["$pid"]="$kind"
        if launcher="$(launcher_ancestor "$pid")"; then
            owner_launchers["$pid"]="$launcher"
            launchers["$launcher"]=1
        fi
    done

    printf 'Stopping previous drone processes using the required ports:\n'
    for pid in "${!owners[@]}"; do
        printf '  PID %s (%s), port(s)%s\n' \
            "$pid" "${owner_kinds[$pid]}" "${owner_ports[$pid]}"
    done

    # Prefer signaling an existing launcher so it can preserve controller-first
    # zero-thrust cleanup and stop all of its children itself.
    for launcher in "${!launchers[@]}"; do
        kill -INT "$launcher" 2>/dev/null || true
    done

    # Processes without a launcher ancestor are managed directly in safe order.
    for kind in controller ui plant; do
        for pid in "${!owners[@]}"; do
            [[ "${owner_kinds[$pid]}" == "$kind" ]] || continue
            [[ -z "${owner_launchers[$pid]-}" ]] || continue
            if [[ "$kind" == "ui" ]]; then
                stop_ui_process "$pid"
            else
                stop_runtime "previous drone $kind" "$pid"
            fi
        done
    done

    for ((attempt = 0; attempt < 200; attempt++)); do
        all_ports_free "${ports[@]}" && {
            printf 'Previous drone processes stopped; required ports are free.\n'
            return 0
        }
        sleep 0.1
    done

    die "previous drone processes did not release all required ports within 20 seconds."
}

cleanup() {
    local status=$?

    ((SHUTTING_DOWN == 0)) || return
    SHUTTING_DOWN=1
    trap - EXIT INT TERM

    printf '\nStopping the drone HIL loop...\n'

    # Disconnect the dashboard before closing either monitor.
    stop_ui_process "$UI_PID"

    # Keep the plant alive until the controller's safe_shutdown! path has
    # published zero thrust and closed. Then stop the plant.
    stop_runtime "DroneControllerHIL" "$CONTROLLER_PID"
    stop_runtime "DronePlantHIL" "$PLANT_PID"

    printf 'Drone HIL loop stopped.\n'
    exit "$status"
}

check_only=0
case "${1:-}" in
    "")
        ;;
    --check)
        check_only=1
        ;;
    -h|--help)
        usage
        exit 0
        ;;
    *)
        usage >&2
        exit 2
        ;;
esac
[[ $# -le 1 ]] || {
    usage >&2
    exit 2
}

require_command ip
require_command ss
require_command setsid
require_command "$JULIA_BIN"

[[ -f "$PLANT_ENTRYPOINT" ]] ||
    die "DronePlantHIL entrypoint not found: $PLANT_ENTRYPOINT"
[[ -f "$CONTROLLER_ENTRYPOINT" ]] ||
    die "DroneControllerHIL entrypoint not found: $CONTROLLER_ENTRYPOINT"
[[ -f "$UI_ENTRYPOINT" ]] ||
    die "DronePlantHIL UI entrypoint not found: $UI_ENTRYPOINT"

verify_vcan vcan0
verify_vcan vcan2

printf 'Verified vcan0 and vcan2 as UP kernel vcan devices.\n'

if ((check_only)); then
    for port in 8070 9100 9101 9300 9301; do
        verify_port_free "$port"
    done
    printf 'Verified UI port 8070 and monitor ports 9100, 9101, 9300, and 9301 are available.\n'
    printf 'Prerequisite check passed; no runtime was launched.\n'
    exit 0
fi

release_managed_ports 8070 9100 9101 9300 9301
printf 'Verified UI port 8070 and monitor ports 9100, 9101, 9300, and 9301 are available.\n'

trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

printf '\nStarting DronePlantHIL...\n'
setsid "$JULIA_BIN" --startup-file=no --threads=auto \
    --project="$PLANT_DIR" \
    -e 'Base.exit_on_sigint(false); include(ARGS[1])' "$PLANT_ENTRYPOINT" &
PLANT_PID=$!
printf '  PID: %s\n' "$PLANT_PID"

printf 'Starting DroneControllerHIL...\n'
setsid "$JULIA_BIN" --startup-file=no --threads=auto \
    --project="$CONTROLLER_DIR" \
    -e 'Base.exit_on_sigint(false); include(ARGS[1])' "$CONTROLLER_ENTRYPOINT" &
CONTROLLER_PID=$!
printf '  PID: %s\n' "$CONTROLLER_PID"

printf 'Waiting for HIL monitors...\n'
wait_for_service "DronePlantHIL monitors" "$PLANT_PID" 600 9100 9101
wait_for_service "DroneControllerHIL monitors" "$CONTROLLER_PID" 600 9300 9301
printf '  HIL monitors are ready.\n'

printf 'Starting DronePlantHIL Bonito UI...\n'
setsid "$JULIA_BIN" --startup-file=no \
    --project="$UI_DIR" \
    -e 'Base.exit_on_sigint(false); try; include(ARGS[1]); wait(serve_app(config)); catch error; error isa InterruptException || rethrow(); end' \
    "$UI_ENTRYPOINT" &
UI_PID=$!
printf '  PID: %s\n' "$UI_PID"

printf 'Waiting for the Bonito UI...\n'
wait_for_service "DronePlantHIL UI" "$UI_PID" 900 8070

printf '\nDrone HIL runtimes are ready. Use Start in the dashboard to begin.\n'
printf '  vcan0: controller thrust -> plant\n'
printf '  vcan2: plant state -> controller\n'
printf '  Plant monitor:      parameters 9100, stream 9101\n'
printf '  Controller monitor: parameters 9300, stream 9301\n'
printf '  Bonito UI:          http://localhost:8070\n'
printf 'Press Ctrl+C to stop the UI and both runtimes.\n\n'

runtime_status=0
if wait -n "$PLANT_PID" "$CONTROLLER_PID" "$UI_PID"; then
    runtime_status=0
else
    runtime_status=$?
fi

if ! is_running "$PLANT_PID"; then
    printf 'DronePlantHIL exited; stopping the closed loop.\n' >&2
fi
if ! is_running "$CONTROLLER_PID"; then
    printf 'DroneControllerHIL exited; stopping the closed loop.\n' >&2
fi
if ! is_running "$UI_PID"; then
    printf 'DronePlantHIL UI exited; stopping the closed loop.\n' >&2
fi

exit "$runtime_status"
