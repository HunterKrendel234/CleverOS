FROM ros:jazzy-ros-base@sha256:c7f97b40c5f31c00622bad14535a1fda6cc4d650f3c4c1b21e898cb68e68f75c AS builder

ENV DEBIAN_FRONTEND=noninteractive
RUN test "$(dpkg --print-architecture)" = arm64 \
    && apt-get -o Acquire::Retries=3 update \
    && apt-get -o Acquire::Retries=3 install -y --no-install-recommends build-essential debhelper git

COPY build-deb.sh /usr/local/bin/build-rmw-deb
WORKDIR /build
RUN bash /usr/local/bin/build-rmw-deb

FROM scratch AS package
COPY --from=builder /out/ /
