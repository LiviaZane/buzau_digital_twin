FROM ubuntu:24.04

ENV DEBIAN_FRONTEND=noninteractive
ENV SUMO_HOME=/usr/share/sumo
ENV PYTHONPATH=/usr/share/sumo/tools
ENV PYTHONUNBUFFERED=1

# Install SUMO microscopic simulator and base Python virtual environment tools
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

# Create and activate an isolated virtual environment (/opt/venv)
RUN python3 -m venv /opt/venv
ENV PATH="/opt/venv/bin:$PATH"

WORKDIR /app

# Install Python dependencies first to leverage Docker layer caching
COPY requirements.txt .
RUN pip install --no-cache-dir --default-timeout=100 -r requirements.txt

# Copy project source files (excluded paths are filtered via .dockerignore)
COPY . .

RUN mkdir -p /app/reports

CMD ["python3", "run_all_scenarios.py", "--case", "all"]
