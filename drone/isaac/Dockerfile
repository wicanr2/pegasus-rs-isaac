# Isaac 6.2 加上 Pegasus 需要、映像沒附的 pymavlink 與 pyserial（序列埠 HITL），以及剖析用的 py-spy。
# 建置：docker build -t ct1-isaac:6.2.0-mav drone/isaac
FROM nvcr.io/nvidia/isaac-sim:6.2.0
RUN /isaac-sim/python.sh -m pip install --no-cache-dir pymavlink==2.4.50 pyserial==3.5 py-spy==0.4.4 \
 && /isaac-sim/python.sh -m pip freeze | grep -i -E "^(pymavlink|pyserial|lxml|fastcrc|py-spy|py_spy)" > /isaac-sim/ct1-pip-added.txt
