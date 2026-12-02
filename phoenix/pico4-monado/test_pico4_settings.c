// Copyright 2026, overpressure contributors.
// SPDX-License-Identifier: BSL-1.0
/*
 * Overpressure Settings' menu, its controllers' page and when that page comes up in front of the
 * wearer, and its updates' page: the updater's status read, and the step its button starts.
 */
#include "pico4_pairing.h"
#include "pico4_settings.h"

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
	// The menu: one entry per page, nothing between or below them, nothing on the page side.
	EXPECT(pico4_settings_menu_hit(100, 120) == PICO4_SETTINGS_LENSES);
	EXPECT(pico4_settings_menu_hit(100, 200) == PICO4_SETTINGS_CONTROLLERS);
	EXPECT(pico4_settings_menu_hit(100, 280) == PICO4_SETTINGS_UPDATES);
	EXPECT(pico4_settings_menu_hit(100, 180) == PICO4_SETTINGS_NONE);
	EXPECT(pico4_settings_menu_hit(100, 256) == PICO4_SETTINGS_NONE);
	EXPECT(pico4_settings_menu_hit(100, 360) == PICO4_SETTINGS_NONE);
	EXPECT(PICO4_SETTINGS_ENTRY_Y + PICO4_SETTINGS_PAGES * PICO4_SETTINGS_ENTRY_STEP <= PICO4_SETTINGS_H);
	EXPECT(pico4_settings_menu_hit(100, 60) == PICO4_SETTINGS_NONE);
	EXPECT(pico4_settings_menu_hit(400, 120) == PICO4_SETTINGS_NONE);
	// Both pages fit beside the menu.
	EXPECT(PICO4_SETTINGS_PAGE_X + PICO4_PANEL_W <= PICO4_SETTINGS_W);
	EXPECT(PICO4_SETTINGS_PAGE_Y + PICO4_PANEL_H <= PICO4_SETTINGS_H);
	EXPECT(PICO4_CONTROLLERS_PAIR_X + PICO4_CONTROLLERS_PAIR_W <= PICO4_CONTROLLERS_W);

	// A hand's Pair button only where it is shown; Close only on the panel in front.
	EXPECT(pico4_controllers_hit(600, 40, true, true, false) == PICO4_CONTROLLERS_PAIR_LEFT);
	EXPECT(pico4_controllers_hit(600, 140, true, true, false) == PICO4_CONTROLLERS_PAIR_RIGHT);
	EXPECT(pico4_controllers_hit(600, 40, false, true, false) == PICO4_CONTROLLERS_NONE);
	EXPECT(pico4_controllers_hit(600, 92, true, true, false) == PICO4_CONTROLLERS_NONE); // between the rows
	EXPECT(pico4_controllers_hit(300, 40, true, true, false) == PICO4_CONTROLLERS_NONE);
	EXPECT(pico4_controllers_hit(600, 440, false, false, true) == PICO4_CONTROLLERS_CLOSE);
	EXPECT(pico4_controllers_hit(600, 440, false, false, false) == PICO4_CONTROLLERS_NONE);

	// In front of the wearer: no controller, no pairing, the setup over, after the wait.
	EXPECT(pico4_settings_rescue(false, true, false, false, 0, 25, PICO4_PAIRING_WAIT_S));
	EXPECT(!pico4_settings_rescue(true, true, false, false, 0, 25, PICO4_PAIRING_WAIT_S)); // the setup pairs
	EXPECT(!pico4_settings_rescue(false, false, false, false, 0, 25, PICO4_PAIRING_WAIT_S)); // no status yet
	EXPECT(!pico4_settings_rescue(false, true, true, false, 0, 25, PICO4_PAIRING_WAIT_S));
	EXPECT(!pico4_settings_rescue(false, true, false, false, 1, 25, PICO4_PAIRING_WAIT_S));
	EXPECT(!pico4_settings_rescue(false, true, false, false, 0, 5, PICO4_PAIRING_WAIT_S));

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
	// The button fits on the page, and only where it is shown.
	EXPECT(PICO4_UPDATES_BUTTON_Y + PICO4_UPDATES_BUTTON_H <= PICO4_PANEL_H);
	EXPECT(PICO4_UPDATES_BUTTON_X >= 0);
	EXPECT(pico4_updates_hit(PICO4_UPDATES_BUTTON_X + 10, PICO4_UPDATES_BUTTON_Y + 10, true));
	EXPECT(!pico4_updates_hit(PICO4_UPDATES_BUTTON_X + 10, PICO4_UPDATES_BUTTON_Y + 10, false));
	EXPECT(!pico4_updates_hit(PICO4_UPDATES_BUTTON_X - 10, PICO4_UPDATES_BUTTON_Y + 10, true));

	if (failures != 0) {
		printf("%d failure(s)\n", failures);
		return 1;
	}
	printf("test_pico4_settings: all checks passed\n");
	return 0;
}
