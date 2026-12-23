#!/bin/sh
# f2_run.sh <agfi-id> [mips-f2 args...] -- on an AWS F2 instance: load henry's AFI into
# FPGA slot 0, then run mips-f2 (built with `make F2=1`) against it.
#   e.g. ./f2_run.sh agfi-0123456789abcdef0 --rom ip28prom.bin --disk irix.img ...
# Needs the AWS FPGA management tools (fpga-load-local-image) from the FPGA Developer AMI.
set -eu
[ $# -ge 1 ] || { echo "usage: $0 <agfi-id> [mips-f2 args...]" >&2; exit 1; }
AGFI=$1
shift
sudo fpga-load-local-image -S 0 -I "$AGFI" -H
sudo fpga-describe-local-image -S 0 -H
exec sudo "$(dirname "$0")/mips-f2" "$@"
