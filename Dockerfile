# Container for the live link: Hugging Face Space (Docker SDK, CPU Upgrade: 8 vCPU / 32 GB).
# Hugging Face runs the container as user 1000, so the app files and runs/ belong to that user.
FROM python:3.11-slim
ENV PYTHONUNBUFFERED=1 PIP_NO_CACHE_DIR=1 \
    HANGARSCAN_MODE=standard \
    HANGARSCAN_WORKERS=3
# HANGARSCAN_WORKERS: jobs run in parallel. One run uses ~2 CPU cores and 2.5-4 GB,
# so 3 parallel jobs fit the 8 vCPU / 32 GB CPU Upgrade hardware with headroom.
RUN useradd -m -u 1000 user
WORKDIR /app
COPY requirements.txt .
RUN pip install -r requirements.txt "gradio>=5,<6" "fastapi" "uvicorn"
COPY --chown=user . .
RUN mkdir -p /app/runs && chown -R user /app/runs
USER user
EXPOSE 7860
CMD ["python", "app.py"]
