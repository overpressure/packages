# SPDX-License-Identifier: Unlicense
# shellcheck shell=bash
# The PICO 4's part of preinit before the storage policy (overpressure-base's preinit sources it).
# Powered on by the USB cable: charge, as PICO OS does, until the power key starts the system.
# shellcheck disable=SC2034  # preinit reads OP_BOOT_UNIT
[ "$(cmdline_arg androidboot.mode)" = charger ] && OP_BOOT_UNIT=pico4-charger.target
mkdir -p /run/pico4
# Volume up held while the headset is switched on: overpressure's recovery and its menu, without a computer
# (phoenix's docs/recovery.md, "The menu"). Not in charger mode, where the cable switched it on; pico4-recovery-ui reads
# the key's state (exit 0: held). Before the data partition, so that broken data does not stand in the way.
if [ -z "${OP_BOOT_UNIT:-}" ] && command -v pico4-recovery-ui > /dev/null 2>&1 && pico4-recovery-ui --held volume-up; then
	log "volume up held: restarting into overpressure's recovery"
	"$OP_REBOOT" recovery
	sleep 30
fi
