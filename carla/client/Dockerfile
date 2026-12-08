# CARLA 1.0 用戶端：carla wheel 取自 carlasim/carla:1.0 的 PythonAPI/carla/dist（cp312）。
# 建置目錄要先放入映像內的 wheel，指令見根目錄 README「CARLA 上飛一次」。
FROM python:3.12-slim
RUN apt-get update && apt-get install -y --no-install-recommends ffmpeg && rm -rf /var/lib/apt/lists/*
COPY carla-1.0-cp312-cp312-linux_x86_64.whl /tmp/
RUN pip install --no-cache-dir /tmp/carla-1.0-cp312-cp312-linux_x86_64.whl \
 && pip freeze > /opt/pip-freeze.txt && ffmpeg -version | head -1 > /opt/ffmpeg-version.txt
