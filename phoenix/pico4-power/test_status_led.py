# SPDX-License-Identifier: Unlicense
"""The status LED as PICO OS sets it (docs/internals/cooling.md#the-status-led)."""

from __future__ import annotations

import importlib.machinery
import importlib.util
import sys
import tempfile
import unittest
from pathlib import Path
from unittest import mock

PATH = Path(__file__).resolve().parent / "status-led"
_loader = importlib.machinery.SourceFileLoader("status_led", str(PATH))
_spec = importlib.util.spec_from_loader("status_led", _loader)
assert _spec is not None
tool = importlib.util.module_from_spec(_spec)
# Dataclasses resolve their string annotations through sys.modules.
sys.modules[_spec.name] = tool
_loader.exec_module(tool)

CHARGING, DISCHARGING, NOT_CHARGING, FULL = "Charging", "Discharging", "Not charging", "Full"


def state(
    status: str = DISCHARGING, level: int = 50, temp: int | None = 300, *, plugged: bool = False, screen_on: bool = True
) -> object:
    """Return inputs, by default on battery with the screen on."""
    return tool.Inputs(status=status, level=level, temp=temp, plugged=plugged, screen_on=screen_on)


class BatteryServiceTests(unittest.TestCase):
    def test_charging_colours_by_level(self):
        # updateLightsLocked: if-gt level, 20 and if-gt level, 98.
        for level, light in ((20, tool.CHARGING_LOW), (21, tool.CHARGING), (98, tool.CHARGING), (99, tool.CHARGED)):
            self.assertEqual(tool.battery_light(state(CHARGING, level, plugged=True)), light, level)
        self.assertEqual(tool.battery_light(state(FULL, 100, plugged=True)), tool.CHARGED)
        # FULL below 99 % is still amber: no special case.
        self.assertEqual(tool.battery_light(state(FULL, 97, plugged=True)), tool.CHARGING)

    def test_not_charging_is_left_alone(self):
        for status in (DISCHARGING, NOT_CHARGING):
            self.assertIsNone(tool.battery_light(state(status, plugged=True)))

    def test_temperature_blink_comes_first(self):
        # checkBatteryStatus warns from 45.0 °C to below 58.0 °C, and at 0 °C or below.
        for temp in (450, 579, 0, -50):
            self.assertEqual(tool.battery_light(state(CHARGING, plugged=True, temp=temp)), tool.TEMP_BLINK, temp)
        for temp in (449, 580, 1):
            self.assertEqual(tool.battery_light(state(CHARGING, plugged=True, temp=temp)), tool.CHARGING, temp)

    def test_stock_values(self):
        self.assertEqual(tool.CHARGING, tool.Light(red=80, green=80))
        self.assertEqual(tool.BLUE, tool.Light(blue=255))
        self.assertEqual((tool.LOW_BLINK.on_ms, tool.LOW_BLINK.off_ms), (500, 1000))
        self.assertEqual((tool.TEMP_BLINK.on_ms, tool.TEMP_BLINK.off_ms), (500, 2000))
        self.assertEqual(tool.SHUTDOWN_BLINK, tool.Light(blue=255, on_ms=500, off_ms=1000))


class StockTests(unittest.TestCase):
    def setUp(self):
        self.stock = tool.Stock()

    def test_on_battery_blue_with_the_screen_on(self):
        self.assertEqual(self.stock.step(state()), tool.BLUE)
        # No change, no write.
        self.assertIsNone(self.stock.step(state()))

    def test_low_battery_blinks_below_20(self):
        # notifyLedStatus: level < 20; 20 % not charging is blue.
        self.assertEqual(self.stock.step(state(level=19)), tool.LOW_BLINK)
        self.assertEqual(self.stock.step(state(level=20)), tool.BLUE)

    def test_screen_off_and_on_on_battery(self):
        self.stock.step(state())
        self.assertEqual(self.stock.step(state(screen_on=False)), tool.OFF)
        # Asleep on battery a battery change writes nothing, also when low (led_flashing_when_screen_off is 0).
        self.assertIsNone(self.stock.step(state(level=19, screen_on=False)))
        self.assertEqual(self.stock.step(state(level=21, screen_on=True)), tool.BLUE)

    def test_charging_shows_with_the_screen_on_and_off(self):
        self.assertEqual(self.stock.step(state(CHARGING, 50, plugged=True)), tool.CHARGING)
        # Plugged in, sleep and wake leave the LED alone.
        self.assertIsNone(self.stock.step(state(CHARGING, 50, plugged=True, screen_on=False)))
        self.assertIsNone(self.stock.step(state(CHARGING, 50, plugged=True, screen_on=True)))
        self.assertEqual(self.stock.step(state(CHARGING, 99, plugged=True)), tool.CHARGED)

    def test_full_and_plugged_stays_green(self):
        self.assertEqual(self.stock.step(state(FULL, 100, plugged=True, screen_on=False)), tool.CHARGED)

    def test_plugged_not_charging_is_the_power_managers(self):
        self.assertEqual(self.stock.step(state(NOT_CHARGING, 50, plugged=True, screen_on=False)), tool.OFF)
        self.assertEqual(self.stock.step(state(NOT_CHARGING, 40, plugged=True)), tool.BLUE)
        self.assertEqual(self.stock.step(state(NOT_CHARGING, 10, plugged=True)), tool.LOW_BLINK)

    def test_unplugging(self):
        self.stock.step(state(CHARGING, 60, plugged=True, screen_on=False))
        self.assertEqual(self.stock.step(state(DISCHARGING, 60, screen_on=False)), tool.OFF)
        self.stock.step(state(CHARGING, 60, plugged=True))
        self.assertEqual(self.stock.step(state(DISCHARGING, 60)), tool.BLUE)

    def test_temperature_blink_while_charging(self):
        self.assertEqual(self.stock.step(state(CHARGING, 60, temp=460, plugged=True)), tool.TEMP_BLINK)

    def test_temperature_blink_overwritten_on_battery_with_the_screen_on(self):
        # The power manager's battery broadcast comes after the battery service's light.
        self.assertEqual(self.stock.step(state(temp=460)), tool.BLUE)
        # With the screen off on battery the power manager stays out: the blink shows.
        self.assertEqual(tool.Stock().step(state(temp=460, screen_on=False)), tool.TEMP_BLINK)


class ChargerTests(unittest.TestCase):
    def test_level_colours_and_unplug(self):
        charger = tool.Charger()
        self.assertEqual(charger.step(state(CHARGING, 20, plugged=True)), tool.CHARGING_LOW)
        self.assertIsNone(charger.step(state(CHARGING, 20, plugged=True)))
        self.assertEqual(charger.step(state(CHARGING, 21, plugged=True)), tool.CHARGING)
        self.assertEqual(charger.step(state(CHARGING, 99, plugged=True)), tool.CHARGED)
        self.assertEqual(charger.step(state(DISCHARGING, 99)), tool.OFF)
        self.assertIsNone(charger.step(state(DISCHARGING, 99)))

    def test_charger_mode_from_the_command_line(self):
        with tempfile.TemporaryDirectory() as tmp:
            cmdline = Path(tmp) / "cmdline"
            cmdline.write_text("console=ttyMSM0 androidboot.mode=charger quiet\n")
            self.assertTrue(tool.charger_mode(str(cmdline)))
            cmdline.write_text("androidboot.mode=normal\n")
            self.assertFalse(tool.charger_mode(str(cmdline)))


class SysfsTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.root = Path(self.tmp.name)

    def tearDown(self):
        self.tmp.cleanup()

    def led(self, top: str = "511") -> Path:
        led = self.root / "led"  # rgb:status on the headset; Windows refuses the colon
        led.mkdir()
        (led / "max_brightness").write_text(top + "\n")
        return led

    def test_steady_colour_scaled_to_the_range(self):
        led = self.led()
        tool.Led(str(led)).show(tool.CHARGING)
        self.assertEqual((led / "multi_intensity").read_text(), "160 160 0")
        self.assertEqual((led / "brightness").read_text(), "511")
        self.assertEqual((led / "trigger").read_text(), "none")

    def test_blink_through_the_timer_trigger(self):
        led = self.led()
        tool.Led(str(led)).show(tool.TEMP_BLINK)
        self.assertEqual((led / "multi_intensity").read_text(), "511 0 0")
        self.assertEqual((led / "trigger").read_text(), "timer")
        self.assertEqual(((led / "delay_on").read_text(), (led / "delay_off").read_text()), ("500", "2000"))

    def test_off(self):
        led = self.led()
        tool.Led(str(led)).show(tool.OFF)
        self.assertEqual((led / "brightness").read_text(), "0")

    def test_sample(self):
        battery = self.root / "battery"
        battery.mkdir()
        for name, value in (("capacity", "57"), ("status", "Charging"), ("temp", "312")):
            (battery / name).write_text(value + "\n")
        (self.root / "online").write_text("1\n")
        (self.root / "bl_power").write_text("4\n")
        now = tool.sample(str(battery), str(self.root / "online"), str(self.root / "bl_power"))
        self.assertEqual(now, state(CHARGING, 57, 312, plugged=True, screen_on=False))
        (battery / "capacity").unlink()
        self.assertIsNone(tool.sample(str(battery), str(self.root / "online"), str(self.root / "bl_power")))

    def test_stop_blinks_only_when_the_system_goes_down(self):
        led = self.led()
        for system, expected in (("stopping", "timer"), ("running", None)):
            (led / "trigger").unlink(missing_ok=True)
            result = mock.Mock(stdout=system + "\n")
            with mock.patch.object(tool.subprocess, "run", return_value=result):
                self.assertEqual(tool.main(["--led", str(led), "stop"]), 0)
            trigger = led / "trigger"
            self.assertEqual(trigger.read_text() if trigger.exists() else None, expected, system)


if __name__ == "__main__":
    unittest.main()
