# Portable Ubuntu 22.04 environment for deterministic Holybro X500 V2
# JSBSim + PX4 SITL simulation with FlightGear as a decoupled visual viewer.
FROM ubuntu:22.04

ARG DEBIAN_FRONTEND=noninteractive
ARG JSBSIM_VERSION=v1.2.1
ARG COREMATH_COMMIT=e2e6db2d8dcbef1d586b0c7f10935822d0958d3e

ENV TZ=UTC \
    LANG=C.UTF-8 \
    LC_ALL=C.UTF-8 \
    JSBSIM_ROOT_DIR=/usr/local \
    LD_LIBRARY_PATH=/usr/local/lib

# 1. Core build tools, PX4 SITL dependencies, JSBSim build deps, FlightGear viewer, and verification tools
RUN apt-get update && apt-get install -y --no-install-recommends \
    build-essential \
    ca-certificates \
    ccache \
    cmake \
    curl \
    file \
    flightgear \
    g++ \
    gcc \
    gdb \
    git \
    libexpat1-dev \
    libgl1-mesa-dri \
    libgl1-mesa-glx \
    libssl-dev \
    libxml2-dev \
    libxml2-utils \
    make \
    mesa-utils \
    ninja-build \
    nlohmann-json3-dev \
    pkg-config \
    python3 \
    python3-dev \
    python3-pip \
    python3-setuptools \
    python3-wheel \
    rsync \
    shellcheck \
    stress-ng \
    unzip \
    xvfb \
    zip \
    && rm -rf /var/lib/apt/lists/*

# 2. Python dependencies matching PX4-Autopilot Tools/setup/requirements.txt + analysis tooling
RUN python3 -m pip install --no-cache-dir \
    argcomplete \
    astyle-py==1.1.0 \
    cerberus \
    coverage \
    "empy>=3.3,<4" \
    future \
    "imgtool>=2.0.0" \
    "jinja2>=2.8" \
    jsonschema \
    kconfiglib \
    lark \
    lxml \
    "matplotlib>=3.0" \
    "numpy>=1.21,<2.0" \
    "nunavut>=1.1.0" \
    packaging \
    "pandas>=1.4" \
    pkgconfig \
    psutil \
    pycryptodome \
    pygments \
    "pymavlink>=2.4.42" \
    pynacl \
    pyros-genmsg \
    pyserial \
    "pyulog>=0.5.0" \
    pyyaml \
    requests \
    "setuptools>=39.2.0,<=81.0.0" \
    "six>=1.12.0" \
    "sympy>=1.10.1" \
    "toml>=0.9" \
    "wheel>=0.31.1"

# 3. Build pinned INRIA CORE-MATH correctly-rounded libm override for x86_64 <-> arm64 bit-exactness
COPY coremath_override.c build_coremath.sh /tmp/coremath_scripts/
RUN chmod +x /tmp/coremath_scripts/build_coremath.sh \
    && /tmp/coremath_scripts/build_coremath.sh "${COREMATH_COMMIT}" \
    && rm -rf /tmp/coremath_scripts

# 4. Build pinned JSBSim from source with strict IEEE-754 floating-point flags + CORE-MATH libm
RUN git clone --depth 1 --branch "${JSBSIM_VERSION}" https://github.com/JSBSim-Team/jsbsim.git /tmp/jsbsim \
    && cmake -S /tmp/jsbsim -B /tmp/jsbsim/build -G Ninja \
        -DCMAKE_BUILD_TYPE=Release \
        -DBUILD_SHARED_LIBS=ON \
        -DBUILD_PYTHON_MODULE=OFF \
        -DBUILD_DOCS=OFF \
        -DCMAKE_INSTALL_PREFIX=/usr/local \
        -DCMAKE_CXX_FLAGS="-O2 -fno-fast-math -ffp-contract=off -fno-reciprocal-math -fno-builtin-sincos" \
        -DCMAKE_C_FLAGS="-O2 -fno-fast-math -ffp-contract=off -fno-reciprocal-math -fno-builtin-sincos" \
        -DCMAKE_SHARED_LINKER_FLAGS="-Wl,--no-as-needed -L/usr/local/lib -lcoremath_override" \
    && cmake --build /tmp/jsbsim/build --parallel \
    && cmake --install /tmp/jsbsim/build \
    && ldconfig \
    && rm -rf /tmp/jsbsim

# Allow git operations on host-mounted repositories regardless of UID
RUN git config --system --add safe.directory '*'

WORKDIR /workspace/LX4/sim/x500-jsbsim
CMD ["/bin/bash"]
