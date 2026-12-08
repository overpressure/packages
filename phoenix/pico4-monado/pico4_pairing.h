// Copyright 2026, overpressure contributors.
// SPDX-License-Identifier: BSL-1.0
/*
 * The controllers' pairing as the setup (pico4-onboarding.cpp) and the settings
 * (overpressure-settings.cpp) run it through the driver's pairing socket (pico4_station.h), and
 * Steam's sign-in, apart from SteamVR and drawing so that the tests can reach them.
 */
#pragma once

#include <stdbool.h>
#include <string.h>

//! Seconds after the start or a wake before missing controllers count as missing (they reconnect by themselves).
#define PICO4_PAIRING_WAIT_S 20.0
//! How long each pairing listens, as `pico4-station pair` by default.
#define PICO4_PAIRING_LISTEN_S 60

/*!
 * Whether Steam's out-of-box experience is done: `CompletedOOBE` set to 1 in the client's
 * `registry.vdf` (`~/.steam/registry.vdf`), as the client keeps it (docs/session.md).
 */
static inline bool
pico4_pairing_oobe_done(const char *vdf)
{
	const char *key = "\"CompletedOOBE\"";
	for (const char *p = vdf != NULL ? strstr(vdf, key) : NULL; p != NULL; p = strstr(p + 1, key)) {
		const char *v = p + strlen(key);
		while (*v == ' ' || *v == '\t') {
			v++;
		}
		if (strncmp(v, "\"1\"", 3) == 0) {
			return true;
		}
	}
	return false;
}

/*!
 * Whether the pairing may listen hands-free for a hand whose controller is missing: only when no
 * controller of that hand is paired. A listening makes the station forget the controller paired to
 * its hand, so a paired one that is away (battery out, asleep) is waited for, never listened for:
 * as on PICO OS, which pairs only a hand without a paired controller, and only when asked.
 */
static inline bool
pico4_pairing_may_listen(bool paired)
{
	return !paired;
}

/*!
 * The controller to pair hands-free, among the hands that may be listened for (missing, and
 * pico4_pairing_may_listen): with no controller to point with, the station listens for one hand
 * after the other. 1 left, 2 right, 0 none. @p last is the hand tried last (0 none yet).
 */
static inline int
pico4_pairing_hands_free(bool left_free, bool right_free, int last)
{
	if (left_free && right_free) {
		return last == 1 ? 2 : 1;
	}
	return left_free ? 1 : right_free ? 2 : 0;
}

/*!
 * One answer of the driver's pairing socket for a hand ("left" or "right"): 1 paired, 0 still
 * pairing, -1 failed (refused, no answer, timeout, an error).
 */
static inline int
pico4_pairing_answer(const char *answer)
{
	if (strncmp(answer, "paired ", 7) == 0) {
		return 1;
	}
	return strncmp(answer, "pairing ", 8) == 0 ? 0 : -1;
}

//! The driver's answer to an unpair ("unpaired left"): whether the station forgot the controller.
static inline bool
pico4_pairing_unpaired(const char *answer)
{
	return strncmp(answer, "unpaired ", 9) == 0;
}

/*!
 * The other hand's controller connecting while a pairing listens ("connected right SERIAL"): 1
 * left, 2 right, 0 for any other answer.
 */
static inline int
pico4_pairing_connected(const char *answer)
{
	if (strncmp(answer, "connected left", 14) == 0 && (answer[14] == ' ' || answer[14] == '\0')) {
		return 1;
	}
	return strncmp(answer, "connected right", 15) == 0 && (answer[15] == ' ' || answer[15] == '\0') ? 2 : 0;
}

/*!
 * The driver's status answer ("left connected SERIAL\nright disconnected paired"): each
 * controller's state, and whether it is paired (connected, or "disconnected paired"); false for
 * anything else. The paired pointers may be NULL.
 */
static inline bool
pico4_pairing_parse_status(const char *answer, bool *left, bool *right, bool *left_paired, bool *right_paired)
{
	const char *r = strstr(answer, "\nright ");
	if (strncmp(answer, "left ", 5) != 0 || r == NULL) {
		return false;
	}
	*left = strncmp(answer + 5, "connected", 9) == 0;
	*right = strncmp(r + 7, "connected", 9) == 0;
	if (left_paired != NULL) {
		*left_paired = *left || strncmp(answer + 5, "disconnected paired\n", 20) == 0;
	}
	if (right_paired != NULL) {
		*right_paired = *right || strncmp(r + 7, "disconnected paired", 19) == 0;
	}
	return true;
}
