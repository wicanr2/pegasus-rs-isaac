# PX4 v1.18.0 SITL（px4_sitl_default）。Pegasus 經 TCP 4560 連入，任務腳本經 UDP 14540 連入。
# 建置：docker build --build-arg JOBS=8 -t ct1-px4-sitl:v1.18.0 drone/px4
FROM px4io/px4-dev:v1.18.0@sha256:ef21afe21abd09b13b38b2045ceda42eebb73227e6322d00e0d1aa8ad744582d
ARG PX4_TAG=v1.18.0
ARG JOBS=8
RUN git clone --depth 1 --branch "${PX4_TAG}" --recurse-submodules --shallow-submodules \
      https://github.com/PX4/PX4-Autopilot.git /px4 \
 && git -C /px4 rev-parse HEAD > /px4/.px4_commit
WORKDIR /px4
RUN make px4_sitl_default -j"${JOBS}" \
 && test -x build/px4_sitl_default/bin/px4
