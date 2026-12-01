#!/bin/bash
# Flash the ESP32 of each SafeNet Argon anchor as it is attached to the
# nRF52840 DK's Debug out (P20) SWD cable, then put that Argon's own anchor app
# back on its nRF. Runs until every requested anchor is done.
#
#   tools/argon_esp_watch.sh            # anchors 1 2 3 4
#   tools/argon_esp_watch.sh 2 3 4      # just these
#
# Per Argon: read FICR DEVICEID over SWD (without halting) -> reboot into the
# Adafruit UF2 bootloader (GPREGRET 0x57) -> copy the ESP32 USB bridge .uf2 ->
# esptool through the bridge (the ESP32 MAC must match the table) -> UF2
# bootloader again -> copy the anchor app .uf2. The ARGONBOOT drive is picked by
# the board's USB serial, so another Argon in its bootloader is never written.
# Boards not in the table, including the DK's own nRF (what the J-Link sees
# with nothing on P20), are left alone. After an Argon is done the script waits
# until it is removed before taking the next one.
#
# Needs: JLinkExe, the UF2 bootloader on each Argon (see the argon notes), the
# images below. Paths default to this bench; override with the variables.
set -u

REPO=$(cd "$(dirname "$0")/.." && pwd)
V=${SN_BUILD:-$REPO/build}                           # build dirs, as in the README
ESP_DIR=${SN_ARGON_ESP_BUILD:-$V/esp-argon}          # idf.py build of esp/, Argon config
BRIDGE_UF2=${SN_ARGON_BRIDGE_UF2:-$V/argon-bridge/zephyr/zephyr.uf2}
PY=${SN_ESPTOOL_PY:-$HOME/.espressif/tools/python/v6.1/venv/bin/python}   # has esptool
JLINK_SN=${SN_JLINK_SN:-1050245007}                  # the DK's on-board J-Link
POLL_S=${SN_POLL_S:-3}

# The bench Argons: FICR DEVICEID -> anchor ID, ESP32 MAC, anchor app build dir.
declare -A ANCHOR=( [A7EA43B28A0CB4D5]=1 [0C1B85746B513881]=2 [787A02B8AD463FCB]=3 [EF7720785DB814F4]=4 )
declare -A ESPMAC=( [A7EA43B28A0CB4D5]=7c:87:ce:4c:8f:d8 [0C1B85746B513881]=7c:87:ce:4c:97:84
                    [787A02B8AD463FCB]=7c:87:ce:4c:9a:d4 [EF7720785DB814F4]=7c:87:ce:47:57:00 )
declare -A APPDIR=( [A7EA43B28A0CB4D5]=argon1 [0C1B85746B513881]=argon2
                    [787A02B8AD463FCB]=argon3 [EF7720785DB814F4]=argon4 )

WANT=("$@"); [ ${#WANT[@]} -eq 0 ] && WANT=(1 2 3 4)
declare -A TODO=(); for a in "${WANT[@]}"; do TODO[$a]=1; done

T=$(mktemp -d); trap 'rm -rf "$T"' EXIT
printf 'mem32 0x10000060 2\nexit\n' > "$T/id.jlink"                      # no halt
printf 'connect\nhalt\nw4 0x4000051C 0x57\nr\ngo\nexit\n' > "$T/dfu.jlink"  # -> UF2 bootloader
JL=(JLinkExe -USB "$JLINK_SN" -device nRF52840_xxAA -if SWD -speed 4000 -autoconnect 1 -NoGui 1)

log() { echo "$(date +%T) $*"; }

need() { [ -e "$1" ] || { log "missing $2: $1"; exit 1; }; }
need "$ESP_DIR/flash_args" "ESP32 build (SN_ARGON_ESP_BUILD)"
need "$BRIDGE_UF2" "ESP32 bridge .uf2 (SN_ARGON_BRIDGE_UF2)"
need "$PY" "Python with esptool (SN_ESPTOOL_PY)"
for id in "${!ANCHOR[@]}"; do
	[ -n "${TODO[${ANCHOR[$id]}]:-}" ] || continue
	f=$V/${APPDIR[$id]}/anchor_nrf/zephyr
	need "$f/zephyr.uf2" "anchor ${ANCHOR[$id]} app"
	grep -q "^CONFIG_SN_ANCHOR_ID=${ANCHOR[$id]}$" "$f/.config" ||
		{ log "${APPDIR[$id]} isn't built as anchor ${ANCHOR[$id]}"; exit 1; }
done

read_id() { # FICR DEVICEID of whatever is on the cable, or empty
	"${JL[@]}" -CommandFile "$T/id.jlink" 2>/dev/null | awk '/^10000060 =/{print $3 $4; exit}'
}

uf2_copy() { # $1 = DEVICEID, $2 = .uf2: reboot that Argon into its bootloader and copy
	local id=$1 sw=${1:8:8}${1:0:8} dev m i ser
	"${JL[@]}" -CommandFile "$T/dfu.jlink" >/dev/null 2>&1
	for i in $(seq 1 30); do
		dev=""
		for d in $(lsblk -nro NAME,LABEL | awk '$2=="ARGONBOOT"{print $1}'); do
			ser=$(udevadm info -q property -n /dev/$d | sed -n 's/^ID_SERIAL_SHORT=//p' | tr a-f A-F)
			[[ $ser == *"$id"* || $ser == *"$sw"* ]] && dev=$d
		done
		[ -n "$dev" ] && break
		sleep 0.5
	done
	[ -n "$dev" ] || { log "  no ARGONBOOT drive for $id"; return 1; }
	m=$(lsblk -no MOUNTPOINT /dev/$dev | head -1)
	[ -z "$m" ] && udisksctl mount -b /dev/$dev >/dev/null 2>&1 && m=$(lsblk -no MOUNTPOINT /dev/$dev | head -1)
	[ -n "$m" ] && cp "$2" "$m/" && sync
}

flash_one() { # $1 = DEVICEID
	local id=$1 a=${ANCHOR[$1]} port i m rc
	port=/dev/serial/by-id/usb-SafeNet_Argon_ESP32_bridge_${id:8:8}${id:0:8}-if00
	log "anchor $a ($id): ESP32 bridge"
	uf2_copy "$id" "$BRIDGE_UF2" || return 1
	for i in $(seq 1 30); do [ -e "$port" ] && break; sleep 0.5; done
	[ -e "$port" ] || { log "  bridge port didn't appear"; uf2_copy "$id" "$V/${APPDIR[$id]}/anchor_nrf/zephyr/zephyr.uf2"; return 1; }
	sleep 1
	m=$("$PY" -m esptool -p "$port" -b 115200 --after no-reset read-mac 2>&1 | grep -m1 -o -E "([0-9a-f]{2}:){5}[0-9a-f]{2}")
	if [ "$m" != "${ESPMAC[$id]}" ]; then
		log "  ESP32 MAC '${m:-none}' isn't ${ESPMAC[$id]}: not flashing"
		rc=1
	else
		log "  ESP32 $m: flashing $(basename "$ESP_DIR")"
		(cd "$ESP_DIR" && "$PY" -m esptool -p "$port" -b 460800 --before default-reset \
			--after hard-reset write-flash @flash_args) > "$T/esptool.log" 2>&1
		rc=$?
		i=$(tr '\r' '\n' < "$T/esptool.log" | grep -c "Hash of data verified")
		[ $rc -eq 0 ] && log "  written, $i/3 hashes verified" ||
			{ log "  esptool failed (rc $rc):"; tr '\r' '\n' < "$T/esptool.log" | grep -i -E "error|fatal" | head -3; }
	fi
	log "  anchor $a app back on the nRF"
	uf2_copy "$id" "$V/${APPDIR[$id]}/anchor_nrf/zephyr/zephyr.uf2" || rc=1
	return $rc
}

log "watching J-Link $JLINK_SN for anchors ${WANT[*]}: ESP32 image $ESP_DIR"
last=""
while [ ${#TODO[@]} -gt 0 ]; do
	id=$(read_id)
	if [ "$id" = "$last" ]; then sleep "$POLL_S"; continue; fi
	last=$id
	a=""; [ -n "$id" ] && a=${ANCHOR[$id]:-}  # empty id (mid-swap) isn't a valid key
	if [ -z "$id" ]; then
		:
	elif [ -z "$a" ]; then
		log "board $id on the cable isn't a known Argon (the DK's own nRF reads like this): ignored"
	elif [ -z "${TODO[$a]:-}" ]; then
		log "anchor $a attached: not requested or already done, left alone"
	elif flash_one "$id"; then
		unset "TODO[$a]"
		if [ ${#TODO[@]} -gt 0 ]; then
			log "anchor $a done. Still to do: ${!TODO[*]}; swap in the next one."
		else
			log "anchor $a done."
		fi
	else
		log "anchor $a failed; detach and re-attach it to retry"
	fi
	sleep "$POLL_S"
done
log "all requested anchors done"
