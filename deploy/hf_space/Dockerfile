# Hugging Face Space: pulls the private GitHub repo at build time (secret GH_TOKEN), so the
# code is not published in the Space. Set the secret in Space settings -> Variables and secrets.
FROM python:3.11-slim
RUN apt-get update && apt-get install -y --no-install-recommends gcc git libgomp1 && rm -rf /var/lib/apt/lists/*
RUN useradd -m -u 1000 user
WORKDIR /app
RUN --mount=type=secret,id=GH_TOKEN,mode=0444,required=true \
    git clone --depth 1 https://x-access-token:$(cat /run/secrets/GH_TOKEN)@github.com/revanthavulapati1-wq/hangar-scan.git /app \
    && rm -rf /app/.git
RUN pip install --no-cache-dir -r /app/requirements.txt && sed -i 's/-march=native/-march=x86-64-v2/' /app/build.sh && sh /app/build.sh
RUN chown -R user /app
USER user
ENV PORT=7860 JOBS_DIR=/tmp/jobs
EXPOSE 7860
CMD ["python", "/app/server.py"]
