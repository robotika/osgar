#!/bin/bash

if [ "$#" -lt 2 ]; then
  echo "Usage: $0 <wait-config> <app-config> [additional configs and recording options...]" >&2
  exit 1
fi

wait_config="$1"
shift

while true; do
  echo
  echo "Waiting for release of STOP button"
  sleep 1
  python -m osgar.record "$wait_config" || exit $?

  echo
  echo "Waiting for application run termination"
  sleep 1
  python -m osgar.record "$@"
done
