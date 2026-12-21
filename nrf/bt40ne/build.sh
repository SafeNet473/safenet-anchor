#!/bin/sh
# Builds the anchor for the BT40NE. Usage: build.sh [build dir] [extra cmake args]
here=$(cd "$(dirname "$0")" && pwd)
out=${1:-$here/../../build/bt40ne}
[ $# -gt 0 ] && shift
# Naming a conf for ipc_radio replaces sysbuild/ipc_radio.conf, so it is listed too.
exec env -i HOME="$HOME" PATH=/usr/bin:/bin bash -c '
here=$1; out=$2; shift 2
source ~/safenet/env/ncsenv.sh; cd ~/ncs/v3.4.1
west build -p always -b nrf5340dk/nrf5340/cpuapp --sysbuild -d "$out" "$here/.." -- \
  -Dnrf_DTC_OVERLAY_FILE="$here/app.overlay" -Dnrf_EXTRA_CONF_FILE="$here/app.conf" \
  -Dipc_radio_EXTRA_DTC_OVERLAY_FILE="$here/net.overlay" \
  -Dipc_radio_EXTRA_CONF_FILE="$here/../sysbuild/ipc_radio.conf;$here/net.conf" "$@"' _ "$here" "$out" "$@"
