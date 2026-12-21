FROM python:3.12-slim
RUN pip install --no-cache-dir google-colab-cli==0.8.1 && useradd -m -u 10001 worker
WORKDIR /app
COPY cloud_entry.py colab_job.py decide.py quota_cli.py ./
ENV FRYBOT_ACCESS_FILE=/run/secrets/colab-access FRYBOT_QUOTA_ADAPTER=1 HOME=/home/worker PYTHONDONTWRITEBYTECODE=1
USER worker
ENTRYPOINT ["python", "cloud_entry.py"]
