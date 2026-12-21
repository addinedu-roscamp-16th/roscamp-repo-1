#!/bin/bash
# PC B only. Stage a fresh, isolated image from the selected tracked ROS tree.
set -eo pipefail
src=$(git rev-parse --show-toplevel)
cd "$src"
rev=$(git rev-parse HEAD)
tag=frybot-ros:sim-${rev:0:10}
dir=$(mktemp -d "$HOME/FryBot/releases/sim-${rev:0:10}.XXXXXX")
echo "$dir"
git archive HEAD frybot | tar -x -C "$dir"
cp pc-b/server/releases/ros-72d4697dac/stage.py "$dir/"
mkdir "$dir/image"
cp pc-b/server/ros-docker/image/{entry.sh,health.py,hardware.py} "$dir/image/"
cd "$dir"
unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=99 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export CMAKE_BUILD_PARALLEL_LEVEL=2 MAKEFLAGS=-j2
colcon build --base-paths frybot --merge-install --install-base image/install --parallel-workers 2 --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF > build.log 2>&1 || { tail -40 build.log; exit 1; }
python3 stage.py
cp -a "$HOME/FryBot/releases/ros-72d4697dac/image/root" image/root
cat > image/Dockerfile <<DOCKER
FROM scratch
COPY root/ /
ENV HOME=/home/ane PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1 LANG=C.UTF-8 TZ=Asia/Seoul OPENBLAS_NUM_THREADS=1
WORKDIR /home/ane
ENTRYPOINT ["/bin/bash","/app/entry.sh"]
COPY install/ /opt/frybot/
COPY entry.sh health.py hardware.py manifest.json /app/
ENV FRYBOT_AI_GUIDES_URL=none
USER 1000:1000
LABEL org.opencontainers.image.revision="$rev"
DOCKER
docker build --network none -t "$tag" image > image.log 2>&1 || { tail -20 image.log; exit 1; }
docker run --rm --network none --cap-drop ALL "$tag" python3 -c 'import hashlib,json,pathlib; m=json.load(open("/app/manifest.json"));root=pathlib.Path("/opt/frybot/lib/python3.12/site-packages"); assert all(hashlib.sha256((root/p).read_bytes()).hexdigest()==v for p,v in m.items()); print(len(m),"ROS modules checked")'
echo "$tag"
