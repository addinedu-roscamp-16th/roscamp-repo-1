#!/bin/bash
set -e
cd ~/FryBot
source ros-docker/host-env.bash 73
while true; do
 timeout 18 status73/build/status73 >monitor/metrics/duplicates73.tmp
 mv monitor/metrics/duplicates73.tmp monitor/metrics/duplicates73
 sleep 3
done
