#!/usr/bin/env bash
# Sourced by the Docker runners before creating a simulation container.
running_names="$(docker ps --format '{{.Names}}')" || exit 1
while IFS= read -r running_name; do
    case "$running_name" in
        ridgeback-sim|ridgeback-two-robots|ridgeback-two-robots-nav)
            echo "Simulation already running: $running_name. Stop its launch with Ctrl+C before starting another world." >&2
            exit 1
            ;;
    esac
done <<< "$running_names"
