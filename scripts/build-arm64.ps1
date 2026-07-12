$ErrorActionPreference = 'Stop'
Set-Location (Join-Path $PSScriptRoot '..')

docker buildx build --platform linux/arm64 --load -t unitree-robot-agent:local ./robot-agent
docker run --rm --platform linux/arm64 --entrypoint python3 unitree-robot-agent:local /opt/unitree-agent/unitree_robot_agent.py --self-test
docker compose config
