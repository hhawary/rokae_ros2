#!/bin/sh
# Usage: make_fastdds_profile.sh <other machine's IP> [output file]
set -e
[ -n "$1" ] || { echo "usage: $0 <peer IP> [out.xml]" >&2; exit 1; }
out=${2:-fastdds_peers.xml}
dir=$(dirname "$(readlink -f "$0")")
tpl="$dir/../../share/rokae_isaac_sim/config/fastdds_peers.xml.template"
[ -f "$tpl" ] || tpl="$dir/../config/fastdds_peers.xml.template"
sed "/<address>/s/@PEER_IP@/$1/" "$tpl" > "$out"
echo "wrote $out; now: export FASTRTPS_DEFAULT_PROFILES_FILE=$(readlink -f "$out")"
