#!/usr/bin/env bash
# Build a self-contained environment for wfbsim in wfbsim/.venv (or $WFBSIM_VENV, e.g. for a
# second machine sharing this checkout with another Python version):
#   - wfb-ng at the pinned release (C binaries + wfb_ng Python package), no system install, no root
#   - wfbsim itself (editable)
# Re-running is safe: an existing checkout at the pinned commit is reused.
set -Eeuo pipefail

WFB_NG_REPO=https://github.com/svpcom/wfb-ng.git
WFB_NG_VERSION=26.11
WFB_NG_COMMIT=5ebc4926c50c819ae887665b7c2dc9fb843044f0   # tag wfb-ng-26.11
# Runtime dependencies of wfb_ng (its setup.py declares none; Debian's package supplies these).
WFB_NG_PY_DEPS=(twisted pyroute2 pyserial msgpack jinja2 pyyaml)
PYTHON=${PYTHON:-/usr/bin/python3}

ROOT=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
VENV=${WFBSIM_VENV:-${ROOT}/.venv}
SRC=${ROOT}/build/wfb-ng

if [[ ! -d ${SRC}/.git ]]; then
    git clone --quiet "${WFB_NG_REPO}" "${SRC}"
fi
git -C "${SRC}" fetch --quiet --tags origin
git -C "${SRC}" checkout --quiet "${WFB_NG_COMMIT}"

# wfb_tun (needs libevent) and wfb_rtsp (needs gst-rtsp-server) are not used by the simulator.
# Keep a ccache-wrapped compiler's cache inside the build tree.
CCACHE_DIR=${ROOT}/build/ccache \
    make -C "${SRC}" wfb_rx wfb_tx wfb_keygen wfb_tx_cmd VERSION="${WFB_NG_VERSION}" COMMIT="${WFB_NG_COMMIT}"

"${PYTHON}" -m venv "${VENV}"
"${VENV}/bin/pip" install --quiet --upgrade pip
# Python >= 3.12 venvs carry no setuptools; wfb-ng's setup.py is built in this venv (--no-build-isolation).
"${VENV}/bin/pip" install --quiet setuptools wheel
"${VENV}/bin/pip" install --quiet "${WFB_NG_PY_DEPS[@]}"
(
    cd "${SRC}"
    VERSION=${WFB_NG_VERSION} COMMIT=${WFB_NG_COMMIT} OMIT_DATA_FILES=1 \
        "${VENV}/bin/pip" install --quiet --no-build-isolation .
)
install -m 0755 "${SRC}/wfb_rx" "${SRC}/wfb_tx" "${SRC}/wfb_keygen" "${SRC}/wfb_tx_cmd" "${VENV}/bin/"

"${VENV}/bin/pip" install --quiet -e "${ROOT}"
"${VENV}/bin/pip" freeze --exclude-editable > "${ROOT}/build/requirements-resolved.txt"

"${VENV}/bin/wfb_tx" 2>&1 | grep -m1 -i version || true
echo "wfbsim environment ready: ${VENV}"
