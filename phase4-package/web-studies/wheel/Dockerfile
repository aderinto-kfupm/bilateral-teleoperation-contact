# Builds PyBullet for the browser (Pyodide). Run once; the wheel is committed next to this file.
#   docker build --output type=local,dest=. .
# Recipe: github.com/BasisResearch/pybullet-pyodide (no licence file, so it is fetched at a pinned commit, not copied).
# It compiles the official PyPI sdist (sha256-pinned in its meta.yaml), headless, double precision.
FROM python:3.13-slim AS build
RUN apt-get update && apt-get install -y --no-install-recommends git curl ca-certificates xz-utils bzip2 cmake make patch libatomic1
RUN pip install --no-cache-dir pyodide-cli pyodide-build==0.34.3
RUN pyodide xbuildenv install 0.29.4 && pyodide xbuildenv install-emscripten
RUN git clone https://github.com/BasisResearch/pybullet-pyodide /recipe && git -C /recipe checkout 2f40ca66752c8d9abb281a453741806084bf0f12
WORKDIR /recipe
RUN bash -c 'source "$(pyodide config get emsdk_dir)/emsdk_env.sh" && pyodide build-recipes-no-deps pybullet --recipe-dir packages'

FROM scratch
COPY --from=build /recipe/packages/pybullet/dist/*.whl /
