#!/bin/sh
# SPDX-License-Identifier: Unlicense
# The way into overpressure's recovery from the headset (preinit-early.sh): volume up held at power-on restarts into
# the recovery; without the key, in charger mode or without the screen program nothing happens.
set -eu
here=$(cd "$(dirname "$0")" && pwd)
work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT
mkdir "$work/bin"
# Stand-ins for preinit's helpers and the PICO 4's programs.
cat > "$work/env.sh" <<STUBS
log() { :; }
sleep() { :; }
mkdir() { :; }
cmdline_arg() { [ "\$1" = androidboot.mode ] && cat "$work/mode" 2>/dev/null || true; }
OP_REBOOT=$work/bin/reboot
STUBS
printf '#!/bin/sh\necho "$*" >> %s/reboots\n' "$work" > "$work/bin/reboot"
printf '#!/bin/sh\n[ "$1 $2" = "--held volume-up" ] || exit 2\n[ -e %s/held ]\n' "$work" > "$work/bin/pico4-recovery-ui"
chmod +x "$work/bin/"*

run() { # MODE HELD UI: preinit-early.sh with that boot mode, the key held or not, the screen program there or not
	rm -f "$work/reboots" "$work/held" "$work/mode"
	[ "$1" = normal ] || echo "$1" > "$work/mode"
	[ "$2" = held ] && touch "$work/held"
	if [ "$3" = ui ]; then path=$work/bin:$PATH; else path=/usr/bin:/bin; fi
	(PATH=$path; OP_BOOT_UNIT=; . "$work/env.sh"; . "$here/preinit-early.sh"; echo "unit=${OP_BOOT_UNIT:-}" > "$work/unit")
	cat "$work/reboots" 2>/dev/null || true
}
[ "$(run normal held ui)" = recovery ] || { echo "volume up held: no restart into the recovery"; exit 1; }
[ -z "$(run normal up ui)" ] || { echo "without the key: a restart"; exit 1; }
[ -z "$(run charger held ui)" ] || { echo "charger mode: a restart"; exit 1; }
grep -qx "unit=pico4-charger.target" "$work/unit" || { echo "charger mode lost its unit"; exit 1; }
[ -z "$(run normal held none)" ] || { echo "without the screen program: a restart"; exit 1; }
echo "recovery key: 4 checks passed"
