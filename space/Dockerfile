# ActuatorID Space: Gradio app with Julia installed and ActuatorID compiled at build time.
FROM python:3.11-slim

# Hugging Face runs the container as user 1000; build as that user so the Julia depot and venv are writable.
RUN useradd -m -u 1000 user
USER user
ENV HOME=/home/user \
    PATH=/home/user/venv/bin:$PATH \
    PYTHONUNBUFFERED=1 \
    PYTHON_JULIACALL_THREADS=2 \
    JULIA_NUM_PRECOMPILE_TASKS=2 \
    JULIA_CPU_TARGET="generic;sandybridge,-xsaveopt,clone_all;haswell,-rdrnd,base(1);x86-64-v4,-rdrnd,base(1)" \
    GRADIO_ANALYTICS_ENABLED=False \
    HF_HUB_DISABLE_TELEMETRY=1
WORKDIR /home/user/app

COPY --chown=user requirements.txt .
RUN python -m venv /home/user/venv && pip install --no-cache-dir -r requirements.txt

# Install Julia, ActuatorID.jl and compile it, then fetch the stock SO-101 MuJoCo model, so the first fit starts fast.
# JULIA_CPU_TARGET above makes the compiled code run on whatever x86 CPU the Space lands on.
RUN actuatorid setup && python -c "from actuatorid.models import fetch; fetch('so101')"

COPY --chown=user checks.py app.py ./
EXPOSE 7860
CMD ["python", "app.py"]
