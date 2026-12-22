# Stage 17 – AI video mission on an NVIDIA Jetson

Runs the sunflower AI pipeline (detect -> track -> bloom check -> 6-drone mission plan)
on a real Jetson, inside Docker. Nothing is installed on the Jetson except a Docker image.

## What you need
- Jetson with JetPack 4.6 (Nano B01), 5, 6 (Orin Nano / Orin Nano Super) or 7.
- Docker with the NVIDIA runtime. Check: `docker info | grep -i runtime` shows `nvidia`.
  If Docker is missing: `sudo apt install docker.io nvidia-container-toolkit`,
  then `sudo usermod -aG docker $USER`, log out and in.
- Internet (the first run downloads the image, several GB) and ~15 GB free disk.

## Run
```bash
unzip jetson_package.zip
cd jetson_package
bash run_on_jetson.sh          # on the GPU
bash run_on_jetson.sh --cpu    # same run on the CPU only, for comparison
```
Each run takes a few minutes (CPU runs longer). On a Jetson Nano B01 (4 GB) it
uses smaller images (imgsz 640); add `--show-per-drone 2` for a shorter video.

## Send back
For each run, the folder printed at the end (`videos/mission/<name>_gpu_...` and
`..._cpu_...`): at least `summary.txt` (its `AI SPEED` line is the benchmark),
plus `mission.mp4` if possible.
Also the output of: `cat /etc/nv_tegra_release` and `tegrastats` for a few seconds during a run.
