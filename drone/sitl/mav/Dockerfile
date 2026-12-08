# 任務腳本與影片編碼用的小映像：pymavlink 2.4.50、pyserial 3.5、ffmpeg。
# 建置：docker build -t ct1-mav:2.4.50 drone/sitl/mav
FROM python:3.12-slim
RUN apt-get update && apt-get install -y --no-install-recommends ffmpeg && rm -rf /var/lib/apt/lists/* \
 && pip install --no-cache-dir pymavlink==2.4.50 pyserial==3.5 numpy==2.3.1 \
 && pip freeze > /opt/pip-freeze.txt && ffmpeg -version | head -n 1 > /opt/ffmpeg-version.txt
