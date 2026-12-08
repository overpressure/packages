// Copyright 2026, overpressure contributors.
// SPDX-License-Identifier: BSL-1.0
/*
 * Overpressure Settings' menu, its controllers' page and when that page comes up in front of the
 * wearer, and its updates' page: the updater's status read, and the step its button starts.
 */
#include "pico4_pairing.h"
#include "pico4_settings.h"
#include "pico4_ui_hits.h"

#include <stdio.h>

static int failures;

#define EXPECT(c)                                                                                                      \
	do {                                                                                                           \
		if (!(c)) {                                                                                            \
			printf("line %d: %s\n", __LINE__, #c);                                                         \
			failures++;                                                                                    \
		}                                                                                                      \
	} while (0)

int
main(void)
{
	// The tab's home and its four pages.
	EXPECT(PICO4_SETTINGS_HOME == 0 && PICO4_SETTINGS_PAGES == 5);

	// The About page's versions: the image's version file, and a package's from pacman's database.
	char v[64];
	const char *file = "version=2026.12.0b1\ncommit=2026.12.0b0-13-g8b9e107\nkernel=phoenix/7.2-11\npackages=2026.12.1\n";
	EXPECT(pico4_about_value(file, "kernel", v, sizeof(v)) && strcmp(v, "phoenix/7.2-11") == 0);
	EXPECT(pico4_about_value(file, "packages", v, sizeof(v)) && strcmp(v, "2026.12.1") == 0);
	EXPECT(pico4_about_value(file, "version", v, sizeof(v)) && strcmp(v, "2026.12.0b1") == 0);
	EXPECT(!pico4_about_value(file, "flavour", v, sizeof(v)));
	EXPECT(!pico4_about_value(file, "kern", v, sizeof(v))); // a key is the whole name before =
	EXPECT(pico4_about_package("pico4-monado-25.1.0-23", "pico4-monado", v, sizeof(v)) && strcmp(v, "25.1.0-23") == 0);
	EXPECT(pico4_about_package("deckard-mesa-linux-aarch64-1:26.1.6-1", "deckard-mesa-linux-aarch64", v, sizeof(v)) &&
	       strcmp(v, "1:26.1.6-1") == 0);
	EXPECT(!pico4_about_package("pico4-monado-debug-25.1.0-23", "pico4-monado", v, sizeof(v)));
	EXPECT(!pico4_about_package("steamvr-2.9.4-1", "pico4-monado", v, sizeof(v)));
	// SteamVR's: a version that starts with a letter (Valve's revision).
	EXPECT(pico4_about_package("deckard-steamvr-rel-r25358740+fefbdc82-1", "deckard-steamvr-rel", v, sizeof(v)) &&
	       strcmp(v, "r25358740+fefbdc82-1") == 0);
	EXPECT(!pico4_about_package("deckard-steamvr-session-1.6.1-8", "deckard-steamvr", v, sizeof(v)));

	// In front of the wearer: no controller, no pairing, the setup over, after the wait.
	EXPECT(pico4_settings_rescue(false, true, false, false, 0, 25, PICO4_PAIRING_WAIT_S));
	EXPECT(!pico4_settings_rescue(true, true, false, false, 0, 25, PICO4_PAIRING_WAIT_S)); // the setup pairs
	EXPECT(!pico4_settings_rescue(false, false, false, false, 0, 25, PICO4_PAIRING_WAIT_S)); // no status yet
	EXPECT(!pico4_settings_rescue(false, true, true, false, 0, 25, PICO4_PAIRING_WAIT_S));
	EXPECT(!pico4_settings_rescue(false, true, false, false, 1, 25, PICO4_PAIRING_WAIT_S));
	EXPECT(!pico4_settings_rescue(false, true, false, false, 0, 5, PICO4_PAIRING_WAIT_S));

	// Notices, as PICO OS's controller service raises them (was left, right, left paired, right paired; now the same).
	EXPECT(pico4_settings_notice(1, 1, 1, 1, 0, 1, 1, 1) == PICO4_NOTICE_LEFT_GONE);
	EXPECT(pico4_settings_notice(1, 1, 1, 1, 1, 0, 1, 1) == PICO4_NOTICE_RIGHT_GONE);
	EXPECT(pico4_settings_notice(1, 0, 1, 1, 0, 0, 1, 1) == PICO4_NOTICE_ALL_GONE);
	EXPECT(pico4_settings_notice(1, 1, 1, 1, 0, 0, 1, 1) == PICO4_NOTICE_ALL_GONE);
	// The last paired one unpaired with its own buttons; no notice for an unpaired one that went.
	EXPECT(pico4_settings_notice(1, 0, 1, 0, 0, 0, 0, 0) == PICO4_NOTICE_UNPAIRED);
	EXPECT(pico4_settings_notice(0, 0, 0, 0, 0, 0, 0, 0) == PICO4_NOTICE_NONE);
	EXPECT(pico4_settings_notice(1, 1, 1, 1, 1, 1, 1, 1) == PICO4_NOTICE_NONE);
	EXPECT(pico4_settings_notice(0, 1, 0, 1, 0, 1, 0, 1) == PICO4_NOTICE_NONE);
	EXPECT(pico4_settings_notice(0, 0, 1, 1, 1, 0, 1, 1) == PICO4_NOTICE_NONE); // one came back
	// Battery: the radio's 0-5 from SteamVR's charge; low once, as it reaches 1.
	EXPECT(pico4_settings_battery_level(true, 0.2f) == 1 && pico4_settings_battery_level(true, 0.8f) == 4);
	EXPECT(pico4_settings_battery_level(false, 0.2f) == -1 && pico4_settings_battery_level(true, -1.0f) == -1);
	EXPECT(pico4_settings_battery_low(2, 1) && pico4_settings_battery_low(-1, 1));
	EXPECT(!pico4_settings_battery_low(1, 1) && !pico4_settings_battery_low(1, 0) && !pico4_settings_battery_low(3, 2));

	// The updater's status, as overpressure-update status prints it (json.dumps, indent 1, keys sorted, ASCII).
	struct pico4_updates u;
	EXPECT(pico4_updates_parse("{\n \"available\": {\n  \"bytes\": 10240,\n  \"notes\": \"Changes\\n- \\\"fast\\\" \\u00fcber \\u20ac \\ud83d\\ude00\",\n"
	                           "  \"title\": \"PICO 4 2026.12.0 beta 2\",\n  \"version\": \"2026.12.0b2\"\n },\n"
	                           " \"installed\": \"2026.12.0b1\",\n \"pid\": 42,\n \"state\": \"available\",\n \"time\": 1796167985\n}\n",
	                           &u));
	EXPECT(u.state == PICO4_UPDATES_AVAILABLE);
	EXPECT(strcmp(u.installed, "2026.12.0b1") == 0);
	EXPECT(strcmp(u.version, "2026.12.0b2") == 0);
	EXPECT(strcmp(u.title, "PICO 4 2026.12.0 beta 2") == 0);
	EXPECT(strcmp(u.notes, "Changes\n- \"fast\" \xC3\xBC" "ber \xE2\x82\xAC \xF0\x9F\x98\x80") == 0);
	EXPECT(strcmp(pico4_updates_action(&u), "download") == 0);
	EXPECT(!u.current);
	// A download's bytes; no button while it runs.
	EXPECT(pico4_updates_parse("{\"done\": 1048576, \"part\": \"packages\", \"state\": \"downloading\", \"total\": 4194304}", &u));
	EXPECT(u.state == PICO4_UPDATES_DOWNLOADING && u.done == 1048576 && u.total == 4194304);
	EXPECT(pico4_updates_fraction(&u) == 0.25);
	EXPECT(pico4_updates_action(&u) == NULL);
	EXPECT(strcmp(u.part, "packages") == 0);
	// Its bytes in the unit that suits the part: a small file is no "0 / 0 MB".
	char bytes[48];
	pico4_updates_bytes(154492, 154492, bytes, sizeof(bytes));
	EXPECT(strcmp(bytes, "151 / 151 KB") == 0);
	pico4_updates_bytes(12ll << 20, 28860316, bytes, sizeof(bytes));
	EXPECT(strcmp(bytes, "12 / 27 MB") == 0);
	pico4_updates_bytes(1288490188ll, 3152019456ll, bytes, sizeof(bytes));
	EXPECT(strcmp(bytes, "1.2 / 2.9 GB") == 0);
	// A step shows from the moment its button is let go; the status from before the press waits until the
	// updater writes a newer one, or the hold is over (a step that never started).
	EXPECT(pico4_updates_starting("check") == PICO4_UPDATES_CHECKING);
	EXPECT(pico4_updates_starting("download") == PICO4_UPDATES_DOWNLOADING);
	EXPECT(pico4_updates_starting("install") == PICO4_UPDATES_INSTALLING);
	struct pico4_updates old = {.state = PICO4_UPDATES_IDLE, .time = 1000};
	EXPECT(!pico4_updates_take(&old, 1005, 1006, 10));
	EXPECT(pico4_updates_take(&old, 1005, 1015, 10));
	EXPECT(pico4_updates_take(&old, 0, 1006, 10));
	struct pico4_updates newer = {.state = PICO4_UPDATES_CHECKING, .time = 1005};
	EXPECT(pico4_updates_take(&newer, 1005, 1006, 10));
	EXPECT(pico4_updates_parse("{\"state\": \"idle\", \"time\": 1796215710}", &u) && u.time == 1796215710);
	// Idle after a check: Check again; ready: Restart and install; installing: nothing.
	EXPECT(pico4_updates_parse("{\"current\": true, \"installed\": \"2026.12.0b2\", \"state\": \"idle\"}", &u));
	EXPECT(u.current && strcmp(pico4_updates_action(&u), "check") == 0);
	EXPECT(pico4_updates_fraction(&u) == 0);
	EXPECT(pico4_updates_parse("{\"available\": {\"version\": \"2026.12.0b2\"}, \"state\": \"ready\"}", &u));
	EXPECT(strcmp(pico4_updates_action(&u), "install") == 0 && strcmp(u.version, "2026.12.0b2") == 0);
	EXPECT(pico4_updates_parse("{\"state\": \"installing\"}", &u) && pico4_updates_action(&u) == NULL);
	// A failure: its reason, and the step that failed again.
	EXPECT(pico4_updates_parse("{\"reason\": \"the battery is below 40 %\", \"state\": \"failed\", \"step\": \"install\"}", &u));
	EXPECT(strcmp(u.reason, "the battery is below 40 %") == 0 && strcmp(pico4_updates_action(&u), "install") == 0);
	EXPECT(pico4_updates_parse("{\"reason\": \"the step stopped\", \"state\": \"failed\"}", &u));
	EXPECT(strcmp(pico4_updates_action(&u), "check") == 0);
	// A key inside a string is no key; an unknown state, no state, cut-off text.
	EXPECT(pico4_updates_parse("{\"reason\": \"\\\"state\\\": \\\"ready\\\"\", \"state\": \"checking\"}", &u));
	EXPECT(u.state == PICO4_UPDATES_CHECKING && strcmp(u.reason, "\"state\": \"ready\"") == 0);
	EXPECT(pico4_updates_parse("{\"state\": \"later\"}", &u) && u.state == PICO4_UPDATES_UNKNOWN && pico4_updates_action(&u) == NULL);
	EXPECT(!pico4_updates_parse("{}", &u));
	EXPECT(!pico4_updates_parse("", &u));
	char cut[8];
	EXPECT(!pico4_json_field("{\"title\": \"no end", "title", cut, sizeof(cut)));
	EXPECT(pico4_json_field("{\"title\": \"a long title\"}", "title", cut, sizeof(cut)) && strcmp(cut, "a long ") == 0);

	// The panels' controls: where the last drawing put them, the top one first, a list's rows cut to its window.
	struct pico4_hits h;
	pico4_hits_clear(&h);
	EXPECT(pico4_hits_add(&h, 1, 100, 100, 200, 72));
	EXPECT(pico4_hits_add(&h, 2, 150, 120, 50, 20)); // drawn over the first
	EXPECT(pico4_hits_at(&h, 160, 125) == 2 && pico4_hits_at(&h, 110, 110) == 1 && pico4_hits_at(&h, 90, 110) == PICO4_HIT_NONE);
	pico4_hits_clip(&h, 200, 400);
	EXPECT(!pico4_hits_add(&h, 3, 0, 100, 500, 80)); // scrolled above the window
	EXPECT(pico4_hits_add(&h, 4, 0, 360, 500, 80));  // half in it: only that half is a row
	EXPECT(pico4_hits_at(&h, 10, 390) == 4 && pico4_hits_at(&h, 10, 410) == PICO4_HIT_NONE);
	// The thumbstick scrolls a list by rows, never past its ends; a chosen row comes into view.
	EXPECT(pico4_list_scroll(0, 1, 4, 31) == 1 && pico4_list_scroll(0, -1, 4, 31) == 0 && pico4_list_scroll(27, 1, 4, 31) == 27);
	EXPECT(pico4_list_scroll(0, 1, 4, 3) == 0); // fewer rows than the window
	EXPECT(pico4_list_reveal(0, 10, 4, 31) == 7 && pico4_list_reveal(8, 3, 4, 31) == 3 && pico4_list_reveal(2, 4, 4, 31) == 2);
	// Smooth scrolling's deltas add up to whole steps; turning back starts afresh.
	float acc = 0;
	EXPECT(pico4_scroll_steps(&acc, 0.4f) == 0 && pico4_scroll_steps(&acc, 0.4f) == 0 && pico4_scroll_steps(&acc, 0.4f) == 1);
	EXPECT(acc > 0.19f && acc < 0.21f);
	EXPECT(pico4_scroll_steps(&acc, 2.5f) == 2);
	EXPECT(pico4_scroll_steps(&acc, -0.6f) == 0 && pico4_scroll_steps(&acc, -0.6f) == -1);

	if (failures != 0) {
		printf("%d failure(s)\n", failures);
		return 1;
	}
	printf("test_pico4_settings: all checks passed\n");
	return 0;
}
