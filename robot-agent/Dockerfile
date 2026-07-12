FROM ros:humble-ros-base-jammy

ENV DEBIAN_FRONTEND=noninteractive \
    PYTHONDONTWRITEBYTECODE=1 \
    PYTHONUNBUFFERED=1

RUN apt-get update && apt-get install -y --no-install-recommends \
    ffmpeg \
    iputils-ping \
    python3-pip \
    ca-certificates \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /opt/unitree-agent
COPY requirements.txt ./
RUN pip3 install --no-cache-dir -r requirements.txt
COPY src/unitree_robot_agent.py ./unitree_robot_agent.py
COPY docker-entrypoint.sh /usr/local/bin/unitree-agent
RUN chmod 0755 /usr/local/bin/unitree-agent

ENTRYPOINT ["/usr/local/bin/unitree-agent"]
