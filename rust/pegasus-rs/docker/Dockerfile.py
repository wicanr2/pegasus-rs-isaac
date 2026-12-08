# ct1-pegrs-py：pegasus-rs 對拍、MAVLink 與效能測試的 Python 環境。
# 建置：docker build -t ct1-pegrs-py:3.12-r1 -f docker/Dockerfile.py docker/（工作目錄 rust/pegasus-rs）
# 基底以 digest 固定（Python 3.12.16，Debian 13，glibc 2.41）；套件版本見 requirements.txt。
FROM python:3.12-slim@sha256:aa943ce411423c7582288f18707ff66eddcbaeb510502d747a72aeb34f30d159
COPY requirements.txt /tmp/requirements.txt
RUN pip install --no-cache-dir --disable-pip-version-check --no-deps -r /tmp/requirements.txt \
 && pip check \
 && python -c "import numpy, scipy, pymavlink; print(numpy.__version__, scipy.__version__)"
