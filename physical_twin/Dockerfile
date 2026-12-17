FROM python:3.11-slim

RUN apt-get update && apt-get install -y --no-install-recommends \
    sumo \
    sumo-tools \
    && rm -rf /var/lib/apt/lists/*

ENV SUMO_HOME=/usr/share/sumo
ENV PYTHONUNBUFFERED=1

WORKDIR /app

COPY physical_twin/requirements.txt /app/physical_twin/requirements.txt
RUN pip install --no-cache-dir -r /app/physical_twin/requirements.txt

COPY physical_twin/ /app/physical_twin/

CMD ["python", "/app/physical_twin/physical_twin.py"]

