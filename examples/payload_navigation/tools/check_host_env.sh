#!/usr/bin/env bash
# ---------------------------------------------------------------------------
# Host environment check for examples/payload_navigation
# (Pegasus Simulator v5.1.0 / Isaac Sim 5.1.0 on Ubuntu 22.04 or 24.04)
#
# Read-only: prints info and a PASS / WARN / FAIL summary. Nothing is changed.
# Usage:
#     bash tools/check_host_env.sh
#     bash tools/check_host_env.sh 2>&1 | tee host_env_report.txt
# ---------------------------------------------------------------------------
set -u

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"
REPO_ROOT="$(cd "$PROJECT_DIR/../.." && pwd)"

PASS=0
WARN=0
FAIL=0
ok()   { echo "  [ OK ] $*"; PASS=$((PASS + 1)); }
warn() { echo "  [WARN] $*"; WARN=$((WARN + 1)); }
fail() { echo "  [FAIL] $*"; FAIL=$((FAIL + 1)); }
section() { echo; echo "===== $* ====="; }

echo "payload_navigation host environment check"
echo "date: $(date -Is 2>/dev/null || date)"
echo "user: ${USER:-unknown}@${HOSTNAME:-unknown}   pwd: $(pwd)"

# ---------------------------------------------------------------------------
section "1. OS / CPU / RAM / disk"
# ---------------------------------------------------------------------------
if [ -r /etc/os-release ]; then
    # shellcheck disable=SC1091
    . /etc/os-release
    echo "  OS: ${PRETTY_NAME:-unknown}  kernel: $(uname -r)  arch: $(uname -m)"
    case "${VERSION_ID:-}" in
        22.04|24.04) ok "Ubuntu ${VERSION_ID} is supported by Isaac Sim 5.1" ;;
        20.04) fail "Ubuntu 20.04 is NOT supported by Isaac Sim 5.1 (needs 22.04 or 24.04)" ;;
        *) warn "Ubuntu/OS '${VERSION_ID:-unknown}' not officially tested for Isaac Sim 5.1" ;;
    esac
else
    warn "/etc/os-release not found; cannot verify Ubuntu version"
fi
echo "  CPU cores: $(nproc 2>/dev/null || echo '?')"
if command -v free >/dev/null 2>&1; then
    RAM_GB=$(free -g | awk '/^Mem:/ {print $2}')
    echo "  RAM: ${RAM_GB} GB"
    if [ "${RAM_GB:-0}" -ge 32 ]; then
        ok "RAM ${RAM_GB} GB >= 32 GB (Isaac Sim 5.1 minimum)"
    else
        warn "RAM ${RAM_GB} GB < 32 GB: expect to lower --num_envs / close desktop apps"
    fi
fi
if command -v swapon >/dev/null 2>&1; then
    SWAP_TOTAL=$(swapon --noheadings --show 2>/dev/null | awk '{s+=$3} END {print s+0}')
    echo "  swap: ${SWAP_TOTAL} MB (0 means no swap configured)"
fi
df -h "$HOME" 2>/dev/null | sed 's/^/  disk: /'
AVAIL_GB=$(df -Pk "$HOME" 2>/dev/null | awk 'NR==2 {print int($4/1048576)}')
if [ -n "${AVAIL_GB:-}" ]; then
    if [ "$AVAIL_GB" -ge 80 ]; then
        ok "free disk on \$HOME: ${AVAIL_GB} GB"
    elif [ "$AVAIL_GB" -ge 50 ]; then
        warn "free disk on \$HOME: ${AVAIL_GB} GB (>= 50 GB, tight for Isaac Sim caches)"
    else
        fail "free disk on \$HOME: ${AVAIL_GB} GB (< 50 GB needed for Isaac Sim / assets)"
    fi
fi

# ---------------------------------------------------------------------------
section "2. NVIDIA GPU / driver"
# ---------------------------------------------------------------------------
if command -v nvidia-smi >/dev/null 2>&1; then
    if nvidia-smi >/dev/null 2>&1; then
        nvidia-smi --query-gpu=name,driver_version,memory.total,memory.used --format=csv,noheader 2>/dev/null | sed 's/^/  GPU: /'
        DRIVER=$(nvidia-smi --query-gpu=driver_version --format=csv,noheader 2>/dev/null | head -1 | tr -d ' ')
        echo "  driver: ${DRIVER:-unknown}"
        DRIVER_MAJOR=${DRIVER%%.*}
        if [ -n "${DRIVER_MAJOR:-}" ] && [ "$DRIVER_MAJOR" -ge 580 ] 2>/dev/null; then
            ok "driver major ${DRIVER_MAJOR} >= 580 (Isaac Sim 5.1 tested with 580.65.06+)"
        else
            warn "driver ${DRIVER:-unknown}: Isaac Sim 5.1 lists 580.65.06+ for Linux; upgrade if Isaac fails to start"
        fi
        VRAM=$(nvidia-smi --query-gpu=memory.total --format=csv,noheader,nounits 2>/dev/null | head -1 | tr -d ' ')
        if [ -n "${VRAM:-}" ]; then
            echo "  VRAM: ${VRAM} MiB"
            if [ "$VRAM" -ge 16000 ]; then
                ok "VRAM >= 16 GB"
            elif [ "$VRAM" -ge 12000 ]; then
                warn "VRAM ${VRAM} MiB (< 16 GB official minimum): start with --gui only for visual check; headless experiments are lighter"
            else
                warn "VRAM ${VRAM} MiB is very low for Isaac Sim 5.1 (expect OOM on heavy scenes)"
            fi
        fi
    else
        fail "nvidia-smi exists but fails: NVIDIA driver not loaded / not installed"
    fi
else
    fail "nvidia-smi not found: no NVIDIA driver in this environment"
fi

# ---------------------------------------------------------------------------
section "3. Vulkan / display"
# ---------------------------------------------------------------------------
if command -v vulkaninfo >/dev/null 2>&1; then
    VK_DEV=$(timeout 20 vulkaninfo --summary 2>/dev/null | grep -m1 -E "deviceName" | sed 's/^ *//')
    if [ -n "${VK_DEV:-}" ]; then
        ok "vulkaninfo works: ${VK_DEV}"
    else
        warn "vulkaninfo exists but returned no device (headless rendering may fail)"
    fi
else
    warn "vulkaninfo not installed (apt install vulkan-tools) — cannot confirm Vulkan device; not fatal if Isaac Sim starts"
fi
ls /usr/share/vulkan/icd.d 2>/dev/null | grep -i -E "nvidia|lvp" | sed 's/^/  ICD: /' || true
if [ -n "${DISPLAY:-}" ]; then
    echo "  DISPLAY=${DISPLAY} (GUI mode possible if you have X/Wayland access)"
else
    warn "DISPLAY is empty: use --gui only via remote desktop/VNC; otherwise run headless (default)"
fi

# ---------------------------------------------------------------------------
section "4. Isaac Sim installation"
# ---------------------------------------------------------------------------
ISAAC_PY=""
ISAAC_CANDS=()
[ -n "${ISAACSIM_PATH:-}" ] && ISAAC_CANDS+=("$ISAACSIM_PATH")
[ -n "${ISAACSIM_PYTHON:-}" ] && ISAAC_PY="$ISAACSIM_PYTHON"
ISAAC_CANDS+=("$HOME/isaacsim" "$HOME/isaac_sim" "$HOME/isaac-sim" "$HOME/isaacsim_5.1.0" "/isaacsim" "/opt/isaacsim" "/opt/nvidia/isaac-sim")
FOUND_DIR=""
for d in "${ISAAC_CANDS[@]}"; do
    [ -z "$d" ] && continue
    if [ -x "$d/python.sh" ] || [ -f "$d/isaac-sim.sh" ]; then
        if [ -z "$FOUND_DIR" ]; then FOUND_DIR="$d"; fi
        echo "  candidate: $d  (python.sh: $([ -x "$d/python.sh" ] && echo yes || echo no), isaac-sim.sh: $([ -f "$d/isaac-sim.sh" ] && echo yes || echo no))"
    fi
done
if [ -n "$FOUND_DIR" ]; then
    ok "Isaac Sim directory found: $FOUND_DIR"
    [ -z "$ISAAC_PY" ] && [ -x "$FOUND_DIR/python.sh" ] && ISAAC_PY="$FOUND_DIR/python.sh"
    if [ -f "$FOUND_DIR/VERSION" ]; then echo "  VERSION file: $(head -1 "$FOUND_DIR/VERSION" 2>/dev/null)"; fi
    if [ -f "$FOUND_DIR/isaac-sim.selector.sh" ] || [ -f "$FOUND_DIR/isaac-sim.sh" ]; then :; fi
else
    # limited search under $HOME (maxdepth 4) for python.sh next to an "isaac" path
    FOUND_BY_FIND=$(timeout 15 find "$HOME" -maxdepth 4 -type f -name python.sh -path "*isaac*" 2>/dev/null | head -3)
    if [ -n "$FOUND_BY_FIND" ]; then
        echo "  found by search:"; echo "$FOUND_BY_FIND" | sed 's/^/    /'
        FIRST=$(echo "$FOUND_BY_FIND" | head -1)
        FOUND_DIR="$(dirname "$FIRST")"
        [ -z "$ISAAC_PY" ] && ISAAC_PY="$FIRST"
        ok "Isaac Sim python.sh found: $FIRST"
    else
        fail "Isaac Sim not found in ISAACSIM_PATH, common dirs, or \$HOME (maxdepth 4)"
    fi
fi

if grep -q "isaac_run" "$HOME/.bashrc" 2>/dev/null || grep -q "isaac_run" "$HOME/.zshrc" 2>/dev/null; then
    ok "isaac_run helper is defined in shell rc (~/.bashrc or ~/.zshrc)"
else
    warn "isaac_run helper not found in ~/.bashrc; call \$ISAACSIM_PATH/python.sh <script.py> directly"
fi

if command -v docker >/dev/null 2>&1; then
    DOCKER_IMGS=$(docker images --format '{{.Repository}}:{{.Tag}}' 2>/dev/null | grep -i isaac | head -5)
    if [ -n "$DOCKER_IMGS" ]; then
        ok "Isaac Sim docker image(s) present:"; echo "$DOCKER_IMGS" | sed 's/^/    /'
    else
        echo "  docker found, no local isaac image (fine if using the standalone install)"
    fi
else
    echo "  docker not installed (fine for standalone Isaac Sim)"
fi

# ---------------------------------------------------------------------------
section "5. Pegasus Simulator repo + Python packages"
# ---------------------------------------------------------------------------
if [ -f "$REPO_ROOT/extensions/pegasus.simulator/setup.py" ]; then
    ok "Pegasus Simulator repo present: $REPO_ROOT"
else
    fail "Pegasus Simulator repo not found at $REPO_ROOT (expected extensions/pegasus.simulator/setup.py)"
fi

probe_python() {
    local py="$1"
    local label="$2"
    echo "  --- $label: $py"
    "$py" - "$@" <<'PY' 2>&1 | sed 's/^/    /'
import importlib.util, sys
print("python", sys.version.split()[0], "->", sys.executable)
for mod in ("numpy", "scipy", "torch", "pxr", "isaacsim", "omni", "pegasus"):
    spec = importlib.util.find_spec(mod)
    if spec is None:
        print(f"  no  {mod}")
    else:
        loc = spec.origin or (spec.submodule_search_locations[0] if spec.submodule_search_locations else "?")
        print(f"  yes {mod}  ({loc})")
PY
}

if [ -x "$ISAAC_PY" ]; then
    probe_python "$ISAAC_PY" "Isaac Sim python"
    if "$ISAAC_PY" -c "import importlib.util,sys; sys.exit(0 if importlib.util.find_spec('pegasus') else 1)" >/dev/null 2>&1; then
        ok "pegasus package importable by Isaac Sim python"
    else
        fail "pegasus NOT installed in Isaac Sim python — run: cd $REPO_ROOT/extensions && \"$ISAAC_PY\" -m pip install --editable pegasus.simulator"
    fi
else
    warn "no usable Isaac Sim python.sh found; skipped Isaac python probe"
fi

if command -v python3 >/dev/null 2>&1; then
    probe_python "$(command -v python3)" "system python3"
else
    warn "python3 not found on PATH"
fi

# ---------------------------------------------------------------------------
section "6. Offline project self-test (no Isaac Sim needed)"
# ---------------------------------------------------------------------------
if command -v python3 >/dev/null 2>&1; then
    TEST_OUT=$(cd "$PROJECT_DIR" && timeout 120 python3 -m unittest discover -s tests -t . 2>&1)
    TEST_RC=$?
    echo "$TEST_OUT" | tail -4 | sed 's/^/  /'
    if [ "$TEST_RC" -eq 0 ]; then
        ok "offline unittest suite passed"
    else
        fail "offline unittest suite FAILED (rc=$TEST_RC)"
    fi
else
    fail "python3 missing: cannot run offline tests"
fi

# ---------------------------------------------------------------------------
section "SUMMARY"
# ---------------------------------------------------------------------------
echo "  PASS=$PASS  WARN=$WARN  FAIL=$FAIL"
echo
echo "Next steps (after reading the FAIL/WARN lines above):"
if [ -n "$FOUND_DIR" ] && [ -n "$ISAAC_PY" ]; then
    echo "  1) export ISAACSIM_PATH='$FOUND_DIR'   # if not already in ~/.bashrc"
    echo "  2) cd '$REPO_ROOT/extensions' && \"$ISAAC_PY\" -m pip install --editable pegasus.simulator   # once, if pegasus missing"
    echo "  3) cd '$PROJECT_DIR' && \"$ISAAC_PY\" run_experiment.py --scenario sparse_pillars --planner astar --payload 1.0 --gui"
    echo "     (or in an interactive shell: isaac_run run_experiment.py --scenario sparse_pillars --planner astar --payload 1.0 --gui)"
fi
echo "  4) Send this whole output back for interpretation before the full matrix."
