#!/usr/bin/env bash
# ==============================================================================
# setup_acados.sh
# Automated installer for acados, C libraries, t_renderer, and acados_template
# To be executed inside your container environment.
# ==============================================================================

set -e
REQ_SCRIPT="$(realpath "$0")"

ACADOS_INSTALL_DIR=${1:-"/opt/acados"}
VENV_DIR=${2:-"$HOME/.venv_mpc"}

echo "====================================================="
echo " Setting up acados for ETDV MPC"
echo " Target acados directory : ${ACADOS_INSTALL_DIR}"
echo " Target Python venv     : ${VENV_DIR}"
echo "====================================================="

# 1. Ensure required system build tools
echo "[1/5] Checking required build dependencies..."
if command -v apt-get >/dev/null 2>&1; then
    sudo apt-get update -y && sudo apt-get install -y \
        cmake git build-essential python3-dev python3-pip python3-venv wget libopenblas-dev
fi

# 2. Clone or update acados
echo "[2/5] Fetching acados source repository..."
if [ ! -d "${ACADOS_INSTALL_DIR}" ]; then
    echo "Cloning acados to ${ACADOS_INSTALL_DIR}..."
    sudo git clone https://github.com/acados/acados.git "${ACADOS_INSTALL_DIR}"
    sudo chown -R $(whoami):$(id -gn) "${ACADOS_INSTALL_DIR}" 2>/dev/null || true
else
    echo "Directory ${ACADOS_INSTALL_DIR} already exists."
fi

cd "${ACADOS_INSTALL_DIR}"
# Same commit as .devcontainer/Dockerfile
git checkout "${ACADOS_COMMIT:-5554d3bc81eed3707677350f19409201fcd2a418}"
git submodule update --recursive --init

# 3. Build acados C libraries with CMake
echo "[3/5] Building acados C libraries with qpOASES and HPIPM..."
mkdir -p build && cd build
cmake -DACADOS_WITH_QPOASES=ON \
      -DACADOS_WITH_OPENMP=ON \
      -DCMAKE_BUILD_TYPE=Release \
      -DACADOS_INSTALL_DIR="${ACADOS_INSTALL_DIR}" ..
make -j$(nproc)
make install

# 4. t_renderer: acados_template downloads the build for this architecture on first codegen
echo "[4/5] t_renderer will be fetched by acados_template on first use."

# 5. Set up Python Virtual Environment & acados_template
echo "[5/5] Setting up Python virtual environment and acados_template..."
if [ ! -d "${VENV_DIR}" ]; then
    python3 -m venv "${VENV_DIR}"
fi

source "${VENV_DIR}/bin/activate"
pip install --upgrade pip setuptools wheel
pip install -r "$(dirname "$REQ_SCRIPT")/../python_model/requirements.txt"

# Install acados_template in editable mode
pip install -e "${ACADOS_INSTALL_DIR}/interfaces/acados_template"

echo ""
echo "====================================================="
echo " acados installation completed successfully!"
echo "====================================================="
echo "Add the following environment variables to your ~/.bashrc:"
echo "  export ACADOS_SOURCE_DIR=\"${ACADOS_INSTALL_DIR}\""
echo "  export LD_LIBRARY_PATH=\"${ACADOS_INSTALL_DIR}/lib:\$LD_LIBRARY_PATH\""
echo "  export PATH=\"${ACADOS_INSTALL_DIR}/bin:\$PATH\""
echo "  source \"${VENV_DIR}/bin/activate\""
echo "====================================================="
