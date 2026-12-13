# Local / generic container:  docker build -t hangar-scan . && docker run -p 7860:7860 hangar-scan
FROM python:3.11-slim
RUN apt-get update && apt-get install -y --no-install-recommends gcc libgomp1 && rm -rf /var/lib/apt/lists/*
WORKDIR /app
COPY requirements.txt .
RUN pip install --no-cache-dir -r requirements.txt
COPY . .
RUN sed -i 's/-march=native/-march=x86-64-v2/' build.sh && sh build.sh
ENV PORT=7860 JOBS_DIR=/tmp/jobs
EXPOSE 7860
CMD ["python", "server.py"]
