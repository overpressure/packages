// Copyright 2026, overpressure contributors.
// SPDX-License-Identifier: BSL-1.0
/*
 * The controllers' pairing, as the setup's first step and the settings' panel in front use it.
 *
 *   cc -std=gnu11 -Isrc/xr src/xr/test_pico4_onboarding.c -o test_pico4_onboarding
 */
#include "pico4_onboarding.h"
#include "pico4_pairing.h"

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
	// Steam's OOBE: CompletedOOBE "1" in registry.vdf, whatever the tabs; "0" or missing is not done.
	EXPECT(pico4_pairing_oobe_done("\"Steam\"\n{\n\t\t\"CompletedOOBEStage1\"\t\t\"1\"\n\t\t\"CompletedOOBE\"\t\t\"1\"\n}"));
	EXPECT(!pico4_pairing_oobe_done("\t\"CompletedOOBEStage1\"\t\t\"1\"\n"));
	EXPECT(!pico4_pairing_oobe_done("\t\"CompletedOOBE\"\t\t\"0\"\n"));
	EXPECT(!pico4_pairing_oobe_done(""));
	EXPECT(!pico4_pairing_oobe_done(NULL));

	// Hands-free pairing among the hands it may listen for, one after the other.
	EXPECT(pico4_pairing_hands_free(true, true, 0) == 1);
	EXPECT(pico4_pairing_hands_free(true, true, 1) == 2);
	EXPECT(pico4_pairing_hands_free(true, true, 2) == 1);
	EXPECT(pico4_pairing_hands_free(false, true, 2) == 2);
	EXPECT(pico4_pairing_hands_free(true, false, 1) == 1);
	EXPECT(pico4_pairing_hands_free(false, false, 1) == 0);
	// Only a hand without a paired controller; a paired one away is waited for.
	EXPECT(pico4_pairing_may_listen(false));
	EXPECT(!pico4_pairing_may_listen(true));

	// The pages' texts are in pico4-onboarding.strings (tests/test_onboarding_texts.py).

	// The driver's answers.
	EXPECT(pico4_pairing_answer("pairing left") == 0);
	EXPECT(pico4_pairing_answer("paired left TESTSERIAL0000001") == 1);
	EXPECT(pico4_pairing_answer("timeout left") == -1);
	EXPECT(pico4_pairing_answer("refused right") == -1);
	EXPECT(pico4_pairing_answer("paired left TESTSERIAL0000001 (pairing not stopped)") == 1);
	EXPECT(pico4_pairing_unpaired("unpaired left"));
	EXPECT(pico4_pairing_unpaired("unpaired right"));
	EXPECT(!pico4_pairing_unpaired("refused left"));
	EXPECT(!pico4_pairing_unpaired("noreply right"));
	EXPECT(!pico4_pairing_unpaired("busy left"));
	EXPECT(!pico4_pairing_unpaired("paired left TESTSERIAL0000001"));
	// The other hand reconnecting while one is listened for.
	EXPECT(pico4_pairing_connected("connected left TESTSERIAL0000001") == 1);
	EXPECT(pico4_pairing_connected("connected right TESTSERIAL0000002") == 2);
	EXPECT(pico4_pairing_connected("connected rightish") == 0 && pico4_pairing_connected("paired left X") == 0);
	bool left = false, right = true, left_paired = false, right_paired = true;
	EXPECT(pico4_pairing_parse_status("left connected TESTSERIAL0000001\nright disconnected", &left, &right,
	                                  &left_paired, &right_paired));
	EXPECT(left && !right && left_paired && !right_paired);
	EXPECT(pico4_pairing_parse_status("left disconnected\nright connected TESTSERIAL0000002", &left, &right, NULL,
	                                  NULL));
	EXPECT(!left && right);
	// Paired but away (asleep, in still mode).
	EXPECT(pico4_pairing_parse_status("left disconnected paired\nright disconnected paired", &left, &right,
	                                  &left_paired, &right_paired));
	EXPECT(!left && !right && left_paired && right_paired);
	EXPECT(pico4_pairing_parse_status("left disconnected paired\nright disconnected", &left, &right, &left_paired,
	                                  &right_paired));
	EXPECT(!left && !right && left_paired && !right_paired);
	EXPECT(!pico4_pairing_parse_status("error request", &left, &right, NULL, NULL));

	if (failures != 0) {
		printf("%d failure(s)\n", failures);
		return 1;
	}
	printf("test_pico4_onboarding: all checks passed\n");
	return 0;
}
