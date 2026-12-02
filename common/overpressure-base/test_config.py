# SPDX-License-Identifier: Unlicense
"""The system's policy files: the watchdog and SSH."""

from __future__ import annotations

import configparser
import re
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent


def ini(name: str) -> configparser.ConfigParser:
    """Return a systemd or NetworkManager configuration file of the package, parsed."""
    config = configparser.ConfigParser()
    config.read_string((HERE / name).read_text(encoding="utf-8"))
    return config


def settings(name: str, separator: str | None = None) -> dict[str, str]:
    """Return a file's "key value" lines (sysctl's "key = value" with `separator`), comments left out."""
    found = {}
    for line in (HERE / name).read_text(encoding="utf-8").splitlines():
        if line and not line.startswith("#"):
            key, value = line.split(separator, 1)
            found[key.strip()] = value.strip()
    return found


class WatchdogTests(unittest.TestCase):
    def test_systemd_arms_the_hardware_watchdog(self):
        # qcom_wdt takes at most 30 s; systemd pings at half of it.
        self.assertEqual(ini("system.conf.d-50-overpressure.conf")["Manager"]["RuntimeWatchdogSec"], "30s")


class SshAccessTests(unittest.TestCase):
    """Keys only, on USB and Wi-Fi (docs/security.md), and no key in the package."""

    def test_sshd_takes_keys_only(self):
        sshd = {key: value for key, value in settings("sshd_config.d-50-overpressure.conf").items() if key != "HostKey"}
        self.assertEqual(sshd["PermitRootLogin"], "prohibit-password")
        self.assertEqual(sshd["PermitEmptyPasswords"], "no")
        self.assertEqual(sshd["PasswordAuthentication"], "no")
        self.assertEqual(sshd["KbdInteractiveAuthentication"], "no")
        self.assertEqual(sshd["AuthenticationMethods"], "publickey")

    def test_no_key_in_the_package(self):
        names = [
            p.name
            for p in HERE.iterdir()
            if p.name in ("authorized_keys", "id_ed25519", "id_rsa") or p.name.startswith("ssh_host_")
        ]
        self.assertEqual(names, [])


class UpdaterTests(unittest.TestCase):
    """The updater's units and the rule that lets the session start its steps (overpressure's updates.md)."""

    STEPS = ("check", "download", "install")

    @staticmethod
    def unit(name: str) -> configparser.ConfigParser:
        config = configparser.ConfigParser(interpolation=None)  # %i is systemd's
        config.read_string((HERE / name).read_text(encoding="utf-8"))
        return config

    def test_each_step_runs_the_updater_once_behind_the_session(self):
        unit = self.unit("overpressure-update@.service")
        self.assertEqual(unit["Service"]["Type"], "oneshot")
        self.assertEqual(unit["Service"]["ExecStart"], "/usr/bin/overpressure-update %i")
        self.assertEqual(unit["Service"]["IOSchedulingClass"], "idle")
        # At once when pressed: no wait for network-online.target, which networkd may hold for minutes.
        for name in ("overpressure-update@.service", "overpressure-update-check.service"):
            waits = [self.unit(name)["Unit"].get(key, "") for key in ("After", "Wants", "Requires")]
            self.assertFalse([w for w in waits if "network-online" in w], name)

    def test_the_daily_check_fails_quietly_and_is_enabled(self):
        check = self.unit("overpressure-update-check.service")
        self.assertEqual(check["Service"]["ExecStart"], "/usr/bin/overpressure-update check --scheduled")
        timer = self.unit("overpressure-update-check.timer")
        self.assertEqual(timer["Timer"]["OnCalendar"], "daily")
        self.assertEqual(timer["Timer"]["Persistent"], "true")
        self.assertEqual(timer["Install"]["WantedBy"], "timers.target")
        preset = (HERE / "50-overpressure-base.preset").read_text(encoding="utf-8").splitlines()
        self.assertIn("enable overpressure-update-check.timer", preset)
        self.assertNotIn("overpressure-update@", "\n".join(preset))  # the steps start when the owner asks

    def test_the_session_starts_the_three_steps_and_nothing_else(self):
        rule = (HERE / "50-overpressure-update.rules").read_text(encoding="utf-8")
        units = re.findall(r'"(overpressure-update@[a-z]+\.service)"', rule)
        self.assertEqual(units, [f"overpressure-update@{step}.service" for step in self.STEPS])
        self.assertIn('action.id === "org.freedesktop.systemd1.manage-units"', rule)
        self.assertIn('action.lookup("verb") === "start"', rule)
        self.assertIn("subject.local && subject.active", rule)
        self.assertEqual(rule.count("polkit.Result.YES"), 1)
        self.assertNotIn("Result.AUTH", rule)

    def test_the_package_installs_them(self):
        pkgbuild = (HERE / "PKGBUILD").read_text(encoding="utf-8")
        for name in (
            "overpressure-update@.service",
            "overpressure-update-check.service",
            "overpressure-update-check.timer",
            "50-overpressure-update.rules",
        ):
            self.assertIn(f"        {name}", pkgbuild)
        self.assertIn('"$pkgdir/usr/share/polkit-1/rules.d/50-overpressure-update.rules"', pkgbuild)


if __name__ == "__main__":
    unittest.main()
