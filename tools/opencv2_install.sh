#!/bin/bash

set -euo pipefail

# Configurações
OPENCV_VERSION="4.x"
INSTALL_PREFIX="/usr/local"

echo "Instalando OpenCV2 ${OPENCV_VERSION} com suporte ao GSTREAMER"

if ! command -v uv &>/dev/null; then
    echo "ERROR: 'uv' não encontrado, instale primeiro: https://docs.astral.sh/uv/getting-started/installation/"
    exit 1
fi

if [[ -z "${VIRTUAL_ENV:-}" ]]; then
    echo "ERROR: Nenhum ambiente virtual esta ativo. Rode 'source .venv/bin/activate' primeiro."
    exit 1
fi
echo "Utilizando venv: ${VIRTUAL_ENV}"

# Detectando o gerenciador de pacotes do sistema
if command -v dnf &>/dev/null; then
    PKG_MANAGER="dnf"
    PKG_INSTALL="sudo dnf install -y"
    SYS_DEPS=(
        git cmake gcc gcc-c++ make
        python3 python3-devel
        gstreamer1-devel
        gstreamer1-plugins-base-devel
        gstreamer1-plugins-good
        gstreamer1-plugins-bad-free-devel
        gstreamer1-plugins-ugly-free
        gtk3-devel
        libjpeg-turbo-devel libpng-devel libtiff-devel
        libv4l-devel v4l-utils
        ffmpeg-devel
        eigen3-devel tbb-devel
        pkg-config
    )
elif command -v apt-get &>/dev/null; then
    PKG_MANAGER="apt-get"
    PKG_INSTALL="sudo apt-get install -y"
    SYS_DEPS=(
        git cmake gcc g++ make
        python3 python3-dev
        libgstreamer1.0-dev
        libgstreamer-plugins-base1.0-dev
        gstreamer1.0-plugins-good
        libgstreamer-plugins-bad1.0-dev
        gstreamer1.0-plugins-ugly
        libgtk-3-dev
        libjpeg-dev libpng-dev libtiff-dev
        libv4l-dev v4l-utils
        libavcodec-dev libavformat-dev libswscale-dev
        libeigen3-dev libtbb-dev
        pkg-config
    )
    sudo apt-get update -y
else
    echo "ERROR: Nenhum gerenciador de pacotes suportado encontrado (dnf ou apt-get)."
    exit 1
fi
echo "Usando gerenciador de pacotes: ${PKG_MANAGER}"

# Instalando as dependencias de sistema
echo "Instalando dependencias de sistema..."
${PKG_INSTALL} "${SYS_DEPS[@]}"

# Instalando as dependencias de Python
echo "Instalando dependencias de Python via uv..."
uv pip install --upgrade numpy

# Obtendo informações do ambiente Python
PYTHON_EXEC="${VIRTUAL_ENV}/bin/python"
PYTHON_INCLUDE=$("${PYTHON_EXEC}" -c "import sysconfig; print(sysconfig.get_path('include'))")
NUMPY_INCLUDE=$("${PYTHON_EXEC}"  -c "import numpy; print(numpy.get_include())")
PYTHON_PACKAGES=$("${PYTHON_EXEC}" -c "import sysconfig; print(sysconfig.get_path('purelib'))")

# Criando diretório de build temporário
BUILD_DIR=$(mktemp -d -t opencv-build-XXXXXX)
trap 'echo "Limpando diretório de build ${BUILD_DIR}..."; rm -rf "${BUILD_DIR}"' EXIT

echo "Diretório de build temporário: ${BUILD_DIR}"

# Clonando os repositórios do OpenCV
git clone --branch "${OPENCV_VERSION}" --depth 1 https://github.com/opencv/opencv.git "${BUILD_DIR}/opencv"
git clone --branch "${OPENCV_VERSION}" --depth 1 https://github.com/opencv/opencv_contrib.git "${BUILD_DIR}/opencv_contrib"

# Configurando o build com CMake
cmake -S "${BUILD_DIR}/opencv" -B "${BUILD_DIR}/build" \
    -D CMAKE_BUILD_TYPE=Release \
    -D CMAKE_INSTALL_PREFIX="${INSTALL_PREFIX}" \
    -D OPENCV_GENERATE_PKGCONFIG=ON \
    -D OPENCV_EXTRA_MODULES_PATH="${BUILD_DIR}/opencv_contrib/modules" \
    -D WITH_GSTREAMER=ON \
    -D WITH_CUDA=OFF \
    -D BUILD_EXAMPLES=OFF \
    -D INSTALL_PYTHON_EXAMPLES=OFF \
    -D INSTALL_C_EXAMPLES=OFF \
    -D BUILD_opencv_python2=OFF \
    -D BUILD_opencv_python3=ON \
    -D PYTHON3_EXECUTABLE="${PYTHON_EXEC}" \
    -D PYTHON3_INCLUDE_DIR="${PYTHON_INCLUDE}" \
    -D PYTHON3_NUMPY_INCLUDE_DIRS="${NUMPY_INCLUDE}" \
    -D PYTHON3_PACKAGES_PATH="${PYTHON_PACKAGES}"

# Compilando e instalando o OpenCV
echo "Compilando o OpenCV com $(nproc) cores (isso irá demorar algum tempo)..."
cmake --build "${BUILD_DIR}/build" --parallel "$(nproc)"
echo "Instalando o OpenCV em ${INSTALL_PREFIX}..."
sudo cmake --install "${BUILD_DIR}/build"
sudo ldconfig

# Teste final para verificar se o OpenCV foi instalado corretamente com suporte ao GStreamer
echo "Verificando suporte ao GStreamer..."
GSTREAMER_OK=$("${PYTHON_EXEC}" -c "
import cv2, sys
info = cv2.getBuildInformation()
ok = 'GStreamer' in info and 'YES' in info.split('GStreamer')[1].split('\n')[0]
print('GStreamer support: YES' if ok else 'GStreamer support: NOT FOUND')
sys.exit(0 if ok else 1)
")
echo "${GSTREAMER_OK}"