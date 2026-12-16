FROM python:3.12-slim

RUN pip install --no-cache-dir \
        numpy==2.2.6 \
        scipy==1.15.3 \
        pandas==2.2.3 \
        openpyxl==3.1.5

WORKDIR /app
COPY files /app/files
RUN chmod -R a-w /app/files && mkdir -p /app/output
