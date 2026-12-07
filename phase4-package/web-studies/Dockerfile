# The user-study web app. Build context: phase4-package/ (see ../.dockerignore). The simulation runs in the visitor's
# browser; this container only serves files and stores results.
FROM python:3.12-slim AS build
# robot, table and ground models, from the official PyBullet wheel (so that they are not committed here)
RUN pip download --no-cache-dir --no-deps --only-binary=:all: --platform manylinux2014_x86_64 --python-version 3.11 \
        -d /dl pybullet==3.2.7 \
 && python -c "import glob, zipfile; z = zipfile.ZipFile(glob.glob('/dl/*.whl')[0]); keep = ('pybullet_data/franka_panda/', 'pybullet_data/table/', 'pybullet_data/plane', 'pybullet_data/checker_blue'); z.extractall('/models', [n for n in z.namelist() if n.startswith(keep)])" \
 && rm -rf /dl
COPY . /pkg
ARG SOURCE_COMMIT=unknown
RUN python /pkg/web-studies/make_bundle.py --data /models/pybullet_data --out /site --rev "$SOURCE_COMMIT"

FROM python:3.12-slim
RUN useradd --system --uid 10001 app && mkdir /data && chown app /data
COPY --from=build /site /srv/site
COPY web-studies/server.py /srv/server.py
ENV SITE_DIR=/srv/site DATA_DIR=/data PORT=8000 PYTHONUNBUFFERED=1 PYTHONDONTWRITEBYTECODE=1
USER app
EXPOSE 8000
HEALTHCHECK --interval=30s --retries=5 CMD ["python", "-c", "import urllib.request; urllib.request.urlopen('http://127.0.0.1:8000/healthz', timeout=5)"]
CMD ["python", "/srv/server.py"]
