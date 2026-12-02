# Optional container for the web app (local or any Docker host). The Hugging Face
# Space itself uses the Gradio SDK (see space/README.md), which is free.
FROM python:3.11-slim
ENV PYTHONUNBUFFERED=1 PIP_NO_CACHE_DIR=1 HANGARSCAN_MODE=standard
RUN useradd -m -u 1000 user
WORKDIR /app
COPY requirements.txt .
RUN pip install -r requirements.txt "gradio>=5,<6" "fastapi" "uvicorn"
COPY --chown=user . .
RUN mkdir -p /app/runs && chown -R user /app/runs
USER user
EXPOSE 7860
CMD ["python", "app.py"]
