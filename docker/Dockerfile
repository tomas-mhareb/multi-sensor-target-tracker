# GCC build-and-test environment for the tracker (ADR-007, V0.8.1).
#
# Build from the repository root (the context must be the whole repository):
#   docker build -f docker/Dockerfile -t mstt .
# Run everything CI runs -- C++ unit tests, Python unit tests, all eight scenarios:
#   docker run --rm mstt
#
# This is a test environment, not a deployment image: it exists so a GCC build can
# be reproduced on a machine that has no GCC (docs/runbook.md). Ubuntu 26.04 is the
# release the CI runner reports, so the image and CI compile with the same GCC.
# The base is pinned by release, not digest, and apt installs what that release
# ships on the day of the build; the configure step prints the compiler version so
# every log records what built it.
FROM ubuntu:26.04

# git and ca-certificates are for FetchContent, which clones Eigen and GoogleTest
# by pinned tag (ADR-007).
RUN apt-get update \
 && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
        g++ cmake ninja-build git ca-certificates \
        python3 python3-venv \
 && rm -rf /var/lib/apt/lists/*

# A virtual environment because Ubuntu's system Python refuses pip installs
# (PEP 668). On PATH, so `python` in scripts/end_to_end.sh resolves to it.
RUN python3 -m venv /opt/venv
ENV PATH=/opt/venv/bin:$PATH

WORKDIR /src

# The Python package first, so an edit to C++ code reuses this layer instead of
# reinstalling numpy and matplotlib.
COPY python/ python/
RUN pip install --no-cache-dir -e "./python[dev,video]"

# .dockerignore keeps local builds, virtual environments, run output, and anything
# that could hold a secret out of the image.
COPY . .

RUN cmake -B build -G Ninja -DMSTT_WARNINGS_AS_ERRORS=ON \
 && cmake --build build

CMD ["bash", "-c", "ctest --test-dir build --output-on-failure && pytest python/tests -q && scripts/end_to_end.sh build"]
