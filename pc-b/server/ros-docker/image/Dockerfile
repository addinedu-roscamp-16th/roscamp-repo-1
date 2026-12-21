FROM scratch
COPY root/ /
COPY install/ /opt/frybot/
COPY entry.sh hardware.py health.py /app/
ENV HOME=/home/ane PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1 LANG=C.UTF-8 TZ=Asia/Seoul OPENBLAS_NUM_THREADS=1
USER 1000:1000
WORKDIR /home/ane
ENTRYPOINT ["/bin/bash","/app/entry.sh"]
