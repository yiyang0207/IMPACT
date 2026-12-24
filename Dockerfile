# IMPACT (ICRA 2026): planners and PyBullet evaluation, headless, CPU only.
#
#   docker build -t impact:demo .
#   docker run --rm impact:demo                        # 20 scenes, 4 planners, 1 trial (20 min to 1 hour, 2 CPUs)
#   docker run --rm impact:demo python docker/demo/benchmark.py --scenes scene01 scene08   # a few minutes
#   # keep paths, metrics and figures (<output> must be writable for the user given with --user)
#   docker run --rm --user "$(id -u):$(id -g)" -v <output>:/out -e OUTPUT_DIR=/out impact:demo
#
# GPT-4o is not called: the object costs come from a fixed rule (see docker/demo/benchmark.py), so the success
# rates are not a test of the paper. The exit code covers the working parts; -e STRICT=1 asks for all criteria.
FROM python:3.10-slim-bookworm

RUN apt-get update \
 && apt-get install -y --no-install-recommends ffmpeg libgl1 libgl1-mesa-dri libglx-mesa0 xauth xvfb \
 && rm -rf /var/lib/apt/lists/*

# requirements.txt has no versions and lacks plotly, which simulation/cost_map.py imports.
RUN pip install --no-cache-dir \
    matplotlib==3.9.4 numpy==1.26.4 openai==1.109.1 pillow==11.3.0 plotly==5.24.1 pybullet==3.2.7 \
    scipy==1.13.1 tqdm==4.67.1

WORKDIR /opt/impact
COPY . .

ENV HOME=/tmp MPLBACKEND=Agg MPLCONFIGDIR=/tmp/mpl OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 PYTHONUNBUFFERED=1
RUN useradd --create-home demo
USER demo
CMD ["python", "docker/demo/benchmark.py"]
