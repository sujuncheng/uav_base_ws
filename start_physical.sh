#!/bin/bash
# Start the platform only. No waypoint task or arming request.
exec bash "$(dirname "$0")/scripts/start_livox.sh" platform "$@"
