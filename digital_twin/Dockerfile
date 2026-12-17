FROM python:3.11-slim

WORKDIR /app

COPY digital_twin/requirements.txt /app/digital_twin/requirements.txt
RUN pip install --no-cache-dir -r /app/digital_twin/requirements.txt

COPY digital_twin/ /app/digital_twin/
COPY evaluation/ /app/evaluation/

ENV PYTHONUNBUFFERED=1

CMD ["python", "/app/digital_twin/digital_twin.py"]

