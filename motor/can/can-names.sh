#!/bin/bash
# can-names: fixed interface names + the same bitrate for the CAN USB adapters
# (gs_usb / candleLight, 1d50:606f), whatever order the kernel finds them in.
#
# Called by udev (90-can.rules) for every new CAN interface, with its kernel name as $1.
# Adapters listed in MAP get their name (two-phase rename: every one that moves goes to a
# temporary name first, so a can0 <-> can1 swap works); any other CAN interface sitting on a
# reserved name moves to the first free canN that is not reserved. The interfaces this script
# renamed, and the new one ($1), get BITRATE and are brought up. Interfaces that already have
# the right name are not touched (a bridge running on them is not disturbed).
#
# Installed on the target as /etc/udev/can-names.sh (/etc persists; /home is mounted later).
#   DRYRUN=1 /etc/udev/can-names.sh     prints what it would do, changes nothing
# A replacement adapter needs its serial in MAP:
#   cat /sys/class/net/canX/device/../serial
BITRATE=1000000
NET=${CAN_NAMES_SYSFS:-/sys/class/net}           # (tests point this at a fake tree)
declare -A MAP=(
    [0038003A4730510220353346]=can0
    [003300435550530F20303731]=can1
)

run() {
    if [ -n "$DRYRUN" ]; then echo "would run: $*"; else "$@" || logger -t can-names "failed: $*"; fi
}
say() {
    if [ -n "$DRYRUN" ]; then echo "$*"; else logger -t can-names "$*"; fi
}

exec 9>"${CAN_NAMES_LOCK:-/run/can-names.lock}"
flock -w 10 9                                    # two adapters appear together: one at a time

declare -A SERIAL WANT RESERVED FINAL
for name in "${MAP[@]}"; do RESERVED[$name]=1; done
ifaces=()
for d in "$NET"/*; do
    [ "$(cat "$d/type" 2>/dev/null)" = 280 ] || continue          # 280 = ARPHRD_CAN
    i=${d##*/}
    ifaces+=("$i")
    SERIAL[$i]=$(cat "$d/device/../serial" 2>/dev/null)
    [ -n "${SERIAL[$i]}" ] && [ -n "${MAP[${SERIAL[$i]}]}" ] && WANT[$i]=${MAP[${SERIAL[$i]}]}
done

# who has to move: a mapped adapter not on its name, or an unknown one on a reserved name
moving=()
for i in "${ifaces[@]}"; do
    if [ -n "${WANT[$i]}" ]; then
        [ "$i" != "${WANT[$i]}" ] && moving+=("$i")
    elif [ -n "${RESERVED[$i]}" ]; then
        moving+=("$i")
    fi
done

# final names (unknown adapters: first free, unreserved canN)
taken=" "
for i in "${ifaces[@]}"; do
    [[ " ${moving[*]} " == *" $i "* ]] || taken+="$i "
done
for i in "${moving[@]}"; do
    new=${WANT[$i]}
    if [ -z "$new" ]; then
        n=0
        while [ -n "${RESERVED[can$n]}" ] || [[ "$taken" == *" can$n "* ]]; do n=$((n + 1)); done
        new=can$n
    fi
    FINAL[$i]=$new
    taken+="$new "
done

for i in "${moving[@]}"; do                      # phase 1: out of the way
    run ip link set dev "$i" down
    run ip link set dev "$i" name "cantmp_$i"
done
for i in "${moving[@]}"; do                      # phase 2: final names
    run ip link set dev "cantmp_$i" name "${FINAL[$i]}"
    say "$i (serial ${SERIAL[$i]:-?}) -> ${FINAL[$i]}"
done

# bitrate + up: what was renamed, and the new interface (under its final name)
configure=()
for i in "${moving[@]}"; do configure+=("${FINAL[$i]}"); done
if [ -n "$1" ]; then
    if [ -n "${FINAL[$1]}" ]; then configure+=("${FINAL[$1]}"); else configure+=("$1"); fi
fi
for i in $(printf '%s\n' "${configure[@]}" | sort -u); do
    [ -n "$DRYRUN" ] || [ -d "$NET/$i" ] || continue             # renamed away meanwhile
    run ip link set dev "$i" down
    run ip link set dev "$i" type can bitrate "$BITRATE"
    run ip link set dev "$i" up
    say "$i: bitrate $BITRATE, up"
done
