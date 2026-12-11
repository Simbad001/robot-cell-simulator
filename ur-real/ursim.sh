#!/bin/bash
# Start the official Universal Robots simulator (URSim e-series, UR5e) in Docker inside WSL.
# Usage (as root in WSL):  bash ursim.sh start | stop | status
set -e
NAME=ursim
IMAGE=universalrobots/ursim_e-series:latest

ensure_docker() {
  if ! docker info >/dev/null 2>&1; then
    nohup dockerd >/var/log/dockerd.log 2>&1 &
    for i in $(seq 1 30); do docker info >/dev/null 2>&1 && break; sleep 1; done
  fi
  docker info >/dev/null 2>&1 || { echo "Docker engine did not start (see /var/log/dockerd.log)"; exit 1; }
}

case "${1:-start}" in
  start)
    ensure_docker
    docker image inspect $IMAGE >/dev/null 2>&1 || docker pull $IMAGE
    if docker ps -a --format '{{.Names}}' | grep -qx $NAME; then
      docker start $NAME >/dev/null
    else
      # 6080 = PolyScope in the browser, 29999 dashboard, 30001-30004 script/state/RTDE
      docker run -d --name $NAME -e ROBOT_MODEL=UR5 \
        -p 5900:5900 -p 6080:6080 -p 29999:29999 -p 30001-30004:30001-30004 $IMAGE >/dev/null
    fi
    echo "URSim starting. PolyScope: http://localhost:6080/vnc.html"
    ;;
  stop)   docker stop $NAME >/dev/null 2>&1 && echo "URSim stopped" || echo "URSim was not running" ;;
  status) ensure_docker; docker ps --filter name=$NAME --format '{{.Names}} {{.Status}} {{.Ports}}' ;;
esac
