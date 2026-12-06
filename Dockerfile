FROM ubuntu:24.04

ENV DEBIAN_FRONTEND=noninteractive
ENV SUMO_HOME=/usr/share/sumo
ENV PYTHONPATH=/usr/share/sumo/tools
ENV PYTHONUNBUFFERED=1

# Instalăm SUMO și modulele de bază pentru venv (fără pachetele Python care se suprapun cu pip)
RUN apt-get update && apt-get install -y --no-install-recommends \
    software-properties-common \
    gpg-agent \
    && add-apt-repository -y ppa:sumo/stable \
    && apt-get update && apt-get install -y --no-install-recommends \
    sumo \
    sumo-tools \
    python3 \
    python3-venv \
    python3-pip \
    && rm -rf /var/lib/apt/lists/*

# Creăm și activăm mediul virtual (/opt/venv) pentru toate comenzile viitoare
RUN python3 -m venv /opt/venv
ENV PATH="/opt/venv/bin:$PATH"

WORKDIR /app

# Instalăm curat tot ce este în requirements.txt (cu timeout mărit pentru conexiuni lente)
COPY requirements.txt .
#RUN pip install --no-cache-dir --default-timeout=100 -r requirements.txt
RUN pip install --no-cache-dir --default-timeout=100 -i https://mirrors.aliyun.com/pypi/simple/ -r requirements.txt

COPY broker/ ./broker/
COPY digital_twin/ ./digital_twin/
COPY evaluation/ ./evaluation/
COPY physical_twin/ ./physical_twin/
COPY scenarios/ ./scenarios/
COPY sumo_network/ ./sumo_network/
COPY run_all_scenarios.py .

RUN mkdir -p /app/reports

CMD ["python3", "run_all_scenarios.py", "--case", "all"]

