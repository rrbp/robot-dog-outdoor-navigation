#!/usr/bin/env bash
set -e
cd /home/zhaolab/outdoor_navigation
source application/scripts/field_env.sh
exec python3 -u application/scripts/outdoor_field_session.py "$@"
