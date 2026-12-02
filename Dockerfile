# Container for the live link (Railway; also runs on any Docker host).
# The host sets $PORT; app.py listens on it (default 7860).
FROM python:3.11-slim
ENV PYTHONUNBUFFERED=1 PIP_NO_CACHE_DIR=1 HANGARSCAN_MODE=standard
WORKDIR /app
COPY requirements.txt .
RUN pip install -r requirements.txt "gradio>=5,<6" "fastapi" "uvicorn"
COPY . .
RUN mkdir -p /app/runs
EXPOSE 7860
CMD ["python", "app.py"]
