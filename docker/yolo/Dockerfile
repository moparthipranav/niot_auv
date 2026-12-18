# Keep the established Jetson CUDA/PyTorch/Ultralytics environment as the base.
FROM ultralytics/ultralytics:latest-jetson-jetpack4

# Ultralytics' TensorRT loader wants numpy 1.23.5 on this image (it ships 1.24.4). Without this,
# every `docker run --rm` downloads and installs it again at start-up, needs internet, and the
# new version is not even used until the next start.
RUN pip3 install --no-cache-dir "numpy==1.23.5"

# Never install packages at run time: the vehicle usually has no internet. A missing package
# is then reported in the log instead of being downloaded on every start.
ENV YOLO_AUTOINSTALL=false

COPY src/auv_vision/auv_vision/inference_server.py /opt/auv/inference_server.py

EXPOSE 8765
ENTRYPOINT ["python3", "/opt/auv/inference_server.py"]
