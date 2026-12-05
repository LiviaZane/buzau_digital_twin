FROM ubuntu:24.04

ENV DEBIAN_FRONTEND=noninteractive
ENV SUMO_HOME=/usr/share/sumo
ENV PYTHONUNBUFFERED=1

RUN apt-get update && apt-get install -y --no-install-recommends \
    software-properties-common \
    gpg-agent \
    && add-apt-repository -y ppa:sumo/stable \
    && apt-get update && apt-get install -y --no-install-recommends \
    sumo \
    sumo-tools \
    python3 \
    python3-pip \
    python3-numpy \
    python3-scipy \
    python3-pandas \
    python3-matplotlib \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /app

COPY requirements.txt .
RUN pip3 install --no-cache-dir --break-system-packages --no-deps scikit-fuzzy paho-mqtt

COPY broker/ ./broker/
COPY digital_twin/ ./digital_twin/
COPY evaluation/ ./evaluation/
COPY physical_twin/ ./physical_twin/
COPY scenarios/ ./scenarios/
COPY sumo_network/ ./sumo_network/
COPY run_all_scenarios.py .

RUN mkdir -p /app/reports

CMD ["python3", "run_all_scenarios.py", "--case", "all"]
