#!/bin/bash
uname -m
echo "DOCKER:$(command -v docker || echo none)"
echo "SNAP:$(command -v snap || echo none)"
echo "PX4APT:$(apt-cache search '^px4' | wc -l)"
gz sim --versions 2>/dev/null | head -1
if [ -d /root/PX4-Autopilot ]; then echo SRC_PRESENT; else echo SRC_ABSENT; fi
