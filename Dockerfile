# Blind-Wayfarer: abstract forest simulator (Forest-Pledge and Levy walk), headless.
#
#   docker build -t osrr/xu-yanran__blind_wayfarer:demo .
#   docker run --rm osrr/xu-yanran__blind_wayfarer:demo            # 20 environments, both algorithms
#   docker run --rm osrr/xu-yanran__blind_wayfarer:demo --full     # 500 environments x 2 noise seeds
#   docker run --rm osrr/xu-yanran__blind_wayfarer:demo --verify   # wrapper against the unmodified sim_main.py
#
# Keep the table of all trials: add  -v "$PWD/out:/out" -e OUT_DIR=/out --user "$(id -u):$(id -g)"
FROM python:3.10-slim-bookworm

WORKDIR /opt/blind_wayfarer
COPY simulator/requirements.txt simulator/requirements.txt
RUN pip install --no-cache-dir -r simulator/requirements.txt

COPY simulator simulator
COPY docker docker

ENV SDL_VIDEODRIVER=dummy \
    SDL_AUDIODRIVER=dummy \
    PYGAME_HIDE_SUPPORT_PROMPT=1 \
    MPLBACKEND=Agg \
    PYTHONDONTWRITEBYTECODE=1 \
    PYTHONUNBUFFERED=1

RUN useradd --create-home --uid 1000 demo
USER demo
ENTRYPOINT ["python", "docker/run_trials.py"]
CMD []
