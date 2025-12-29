FROM ros:humble-ros-core-jammy

ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y \
    python3-pip \
    ros-humble-ros2cli \
    ros-humble-ros2param \
    ros-humble-rmw-cyclonedds-cpp \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /app

COPY requirements.txt .
RUN pip3 install -r requirements.txt

COPY web_param_server.py .
COPY templates/ ./templates/

ENV ROS_DOMAIN_ID=42
ENV PYTHONUNBUFFERED=1
ENV ROS_LOCALHOST_ONLY=0
ENV RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

EXPOSE 8080

# Initialize ROS environment and start the web server
CMD ["/bin/bash", "-c", "source /opt/ros/humble/setup.bash && python3 web_param_server.py"]