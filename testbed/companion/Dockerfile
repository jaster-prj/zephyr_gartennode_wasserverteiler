FROM python:3.13-slim AS valve-model-builder

RUN apt-get update \
    && apt-get install -y --no-install-recommends gcc libc6-dev \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /build
COPY testbed/valve_model/valve_model.c /build/valve_model.c
COPY testbed/valve_model/valve_model.h /build/valve_model.h
RUN gcc -std=c99 -O2 -fPIC -shared valve_model.c -lm -o /libvalve_model.so

FROM python:3.13-slim

WORKDIR /app
ENV WASSERVERTEILER_MODEL_LIBRARY=/app/libvalve_model.so
COPY testbed/companion/requirements.txt /app/requirements.txt
RUN pip install --no-cache-dir -r /app/requirements.txt
COPY --from=valve-model-builder /libvalve_model.so /app/libvalve_model.so
COPY testbed/companion/companion.py /app/companion.py
COPY testbed/node_behavior.py /app/node_behavior.py
COPY testbed/valve_model/valve_model.c /app/valve_model/valve_model.c
COPY testbed/valve_model/valve_model.h /app/valve_model/valve_model.h
COPY testbed/profiles/wasserverteiler.json /app/profiles/wasserverteiler.json

CMD ["python", "-u", "/app/companion.py"]
