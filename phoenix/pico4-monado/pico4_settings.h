// Copyright 2026, overpressure contributors.
// SPDX-License-Identifier: BSL-1.0
/*
 * Overpressure Settings' decisions (overpressure-settings.cpp), apart from SteamVR and drawing so
 * that the tests can reach them: its home and pages are what the PICO 4 cannot do the Steam Frame's
 * way: the lenses have no wheel (pico4_lens_panel.h), SteamVR cannot pair its controllers, and the
 * system's updates come from overpressure's updater (overpressure-update) rather than Valve's; and
 * an About page with every part's version.
 */
#pragma once

#include "pico4_lens_panel.h"

#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

// The whole tab, in its pixels, y down, and its width in metres (the pixels' size sets the type's).
#define PICO4_SETTINGS_W 1375
#define PICO4_SETTINGS_H 775
#define PICO4_SETTINGS_M 2.75f
// The panel in front of the wearer for pairing.
#define PICO4_FRONT_W 1000
#define PICO4_FRONT_H 750
#define PICO4_FRONT_M 1.2f

enum pico4_settings_page
{
	PICO4_SETTINGS_HOME,
	PICO4_SETTINGS_LENSES,
	PICO4_SETTINGS_CONTROLLERS,
	PICO4_SETTINGS_UPDATES,
	PICO4_SETTINGS_ABOUT,
	PICO4_SETTINGS_PAGES,
};

/*!
 * Whether the controllers' panel comes up in front of the wearer with the station listening
 * hands-free: no controller connected (as far as the driver said) and no pairing running, the
 * setup over (it pairs itself while it runs) and the controllers given @p wait_s since the start
 * or the last wake (@p since) to reconnect by themselves. A pairing started meanwhile would turn
 * away the controller that reconnects. It listens only for a hand pico4_pairing_hands_free gives.
 */
static inline bool
pico4_settings_rescue(bool setup_pending, bool known, bool left, bool right, int pairing, double since, double wait_s)
{
	return !setup_pending && known && !left && !right && pairing == 0 && since >= wait_s;
}

/*
 * The notice in front of the wearer (a controller gone, a battery low), its time shown, as PICO OS's,
 * and where: nearer than every panel (Steam's dashboard's covered it from 1.5 m, its sort order
 * first or not), a little low.
 */
#define PICO4_NOTICE_W 900
#define PICO4_NOTICE_H 200
#define PICO4_NOTICE_M 0.45f
#define PICO4_NOTICE_S 3.0
#define PICO4_NOTICE_DISTANCE_M 0.75f
#define PICO4_NOTICE_BELOW_M 0.125f

enum pico4_notice
{
	PICO4_NOTICE_NONE,
	PICO4_NOTICE_LEFT_GONE,  //!< the left controller disconnected, the right one is there
	PICO4_NOTICE_RIGHT_GONE, //!< the right controller disconnected, the left one is there
	PICO4_NOTICE_ALL_GONE,   //!< no controller left: headset control is on (pico4_controller.h)
	PICO4_NOTICE_UNPAIRED,   //!< the last paired controller unpaired: headset control is on
};

/*!
 * The notice for a change of the controllers' state (was_* before, the rest now; *_paired: connected,
 * or paired but away), as PICO OS's controller service raises it: once no hand has a paired
 * controller any more, that they are unpaired; else for a controller that disconnected, only while
 * a hand is paired, which one, or that none is left.
 */
static inline enum pico4_notice
pico4_settings_notice(bool was_left,
                      bool was_right,
                      bool was_left_paired,
                      bool was_right_paired,
                      bool left,
                      bool right,
                      bool left_paired,
                      bool right_paired)
{
	if ((was_left_paired || was_right_paired) && !left_paired && !right_paired) {
		return PICO4_NOTICE_UNPAIRED;
	}
	const bool left_gone = was_left && !left, right_gone = was_right && !right;
	if ((!left_gone && !right_gone) || (!left_paired && !right_paired)) {
		return PICO4_NOTICE_NONE;
	}
	if (!left && !right) {
		return PICO4_NOTICE_ALL_GONE;
	}
	return left_gone ? PICO4_NOTICE_LEFT_GONE : PICO4_NOTICE_RIGHT_GONE;
}

/*!
 * A controller's battery level, 0-5 as its radio reports it, from SteamVR's charge (the driver's
 * level / 5); -1 for none.
 */
static inline int
pico4_settings_battery_level(bool has, float charge)
{
	return has && charge >= 0.0f && charge <= 1.0f ? (int)(charge * 5.0f + 0.5f) : -1;
}

//! Whether a battery's level just became low (1), as PICO OS warns: once, as it reaches it.
static inline bool
pico4_settings_battery_low(int last_level, int level)
{
	return level == 1 && last_level != 1;
}

/*
 * The updates' page: overpressure-update's status (`overpressure-update status`, JSON: overpressure's
 * docs/internals/updates.md, "The updater") and the one button that starts its next step.
 */
enum pico4_updates_state
{
	PICO4_UPDATES_UNKNOWN, //!< no status read yet, or one this page does not know
	PICO4_UPDATES_IDLE,
	PICO4_UPDATES_CHECKING,
	PICO4_UPDATES_AVAILABLE,
	PICO4_UPDATES_DOWNLOADING,
	PICO4_UPDATES_READY,
	PICO4_UPDATES_INSTALLING,
	PICO4_UPDATES_FAILED,
};

struct pico4_updates
{
	enum pico4_updates_state state;
	bool current; //!< idle after a check that found nothing newer
	char installed[48], version[48], title[128], notes[640], reason[256], step[16];
	char part[16];          //!< what a download fetches now: update, kernel or packages
	long long done, total;  //!< its bytes; total 0 while its size is not known yet
	long long time;         //!< when the updater wrote it, in seconds since 1970
};

/*!
 * The JSON string whose text starts at @p p (after its opening quote) into @p out (@p size bytes),
 * its escapes decoded to UTF-8; false when it is cut off. Longer text is cut at @p size.
 */
static inline bool
pico4_json_string(const char *p, char *out, size_t size)
{
	size_t n = 0;
	unsigned pending_high = 0; // a UTF-16 high surrogate waiting for its low half
	for (; *p != '\0' && *p != '"'; p++) {
		char put[4];
		size_t len = 1;
		put[0] = *p;
		if (*p == '\\') {
			p++;
			switch (*p) {
			case 'n': put[0] = '\n'; break;
			case 't': put[0] = '\t'; break;
			case 'r': put[0] = '\r'; break;
			case 'b': put[0] = '\b'; break;
			case 'f': put[0] = '\f'; break;
			case '"': case '\\': case '/': put[0] = *p; break;
			case 'u': {
				char hex[5] = {0};
				for (int i = 0; i < 4; i++) {
					if (p[1 + i] == '\0') {
						return false;
					}
					hex[i] = p[1 + i];
				}
				p += 4;
				unsigned cp = (unsigned)strtoul(hex, NULL, 16);
				if (cp >= 0xD800 && cp < 0xDC00) {
					pending_high = cp;
					continue;
				}
				if (cp >= 0xDC00 && cp < 0xE000 && pending_high != 0) {
					cp = 0x10000 + ((pending_high - 0xD800) << 10) + (cp - 0xDC00);
				}
				pending_high = 0;
				if (cp < 0x80) {
					put[0] = (char)cp;
				} else if (cp < 0x800) {
					put[0] = (char)(0xC0 | (cp >> 6));
					put[1] = (char)(0x80 | (cp & 0x3F));
					len = 2;
				} else if (cp < 0x10000) {
					put[0] = (char)(0xE0 | (cp >> 12));
					put[1] = (char)(0x80 | ((cp >> 6) & 0x3F));
					put[2] = (char)(0x80 | (cp & 0x3F));
					len = 3;
				} else {
					put[0] = (char)(0xF0 | (cp >> 18));
					put[1] = (char)(0x80 | ((cp >> 12) & 0x3F));
					put[2] = (char)(0x80 | ((cp >> 6) & 0x3F));
					put[3] = (char)(0x80 | (cp & 0x3F));
					len = 4;
				}
				break;
			}
			case '\0': return false;
			default: put[0] = *p; break;
			}
		}
		if (n + len < size) {
			memcpy(out + n, put, len);
			n += len;
		}
	}
	if (size > 0) {
		out[n < size ? n : size - 1] = '\0';
	}
	return *p == '"';
}

/*!
 * The value of the field @p key in @p json into @p out: a string's text, or a number's or a
 * literal's (true, false). The status's keys are unique at every depth; a key inside a string is
 * escaped there, so it is never taken for one. False without it.
 */
static inline bool
pico4_json_field(const char *json, const char *key, char *out, size_t size)
{
	char quoted[40];
	snprintf(quoted, sizeof(quoted), "\"%s\"", key);
	for (const char *at = strstr(json, quoted); at != NULL; at = strstr(at + 1, quoted)) {
		if (at > json && at[-1] == '\\') {
			continue;
		}
		const char *p = at + strlen(quoted);
		while (*p == ' ' || *p == '\t' || *p == '\n' || *p == '\r') {
			p++;
		}
		if (*p != ':') {
			continue;
		}
		p++;
		while (*p == ' ' || *p == '\t' || *p == '\n' || *p == '\r') {
			p++;
		}
		if (*p == '"') {
			return pico4_json_string(p + 1, out, size);
		}
		size_t n = 0;
		while (p[n] != '\0' && p[n] != ',' && p[n] != '}' && p[n] != ']' && p[n] != '\n' && p[n] != ' ') {
			n++;
		}
		if (n == 0 || n >= size) {
			return false;
		}
		memcpy(out, p, n);
		out[n] = '\0';
		return true;
	}
	return false;
}

//! @p json, overpressure-update's status, into @p u; false when it names no state.
static inline bool
pico4_updates_parse(const char *json, struct pico4_updates *u)
{
	static const char *const names[] = {"", "idle", "checking", "available", "downloading", "ready", "installing", "failed"};
	char state[24], number[32];
	memset(u, 0, sizeof(*u));
	if (!pico4_json_field(json, "state", state, sizeof(state))) {
		return false;
	}
	for (int i = 1; i < (int)(sizeof(names) / sizeof(names[0])); i++) {
		if (strcmp(state, names[i]) == 0) {
			u->state = (enum pico4_updates_state)i;
		}
	}
	u->current = pico4_json_field(json, "current", number, sizeof(number)) && strcmp(number, "true") == 0;
	pico4_json_field(json, "installed", u->installed, sizeof(u->installed));
	pico4_json_field(json, "version", u->version, sizeof(u->version));
	pico4_json_field(json, "title", u->title, sizeof(u->title));
	pico4_json_field(json, "notes", u->notes, sizeof(u->notes));
	pico4_json_field(json, "reason", u->reason, sizeof(u->reason));
	pico4_json_field(json, "step", u->step, sizeof(u->step));
	if (pico4_json_field(json, "done", number, sizeof(number))) {
		u->done = atoll(number);
	}
	if (pico4_json_field(json, "total", number, sizeof(number))) {
		u->total = atoll(number);
	}
	if (pico4_json_field(json, "time", number, sizeof(number))) {
		u->time = atoll(number);
	}
	pico4_json_field(json, "part", u->part, sizeof(u->part));
	return true;
}

/*!
 * The step the page's button starts in @p u's state ("check", "download" or "install"; after a
 * failure the step that failed again), NULL while a step runs or nothing is known.
 */
static inline const char *
pico4_updates_action(const struct pico4_updates *u)
{
	switch (u->state) {
	case PICO4_UPDATES_IDLE: return "check";
	case PICO4_UPDATES_AVAILABLE: return "download";
	case PICO4_UPDATES_READY: return "install";
	case PICO4_UPDATES_FAILED:
		return strcmp(u->step, "download") == 0 ? "download" : strcmp(u->step, "install") == 0 ? "install" : "check";
	default: return NULL;
	}
}

//! A download's share done, 0 to 1 (0 while its size is unknown).
static inline double
pico4_updates_fraction(const struct pico4_updates *u)
{
	if (u->total <= 0) {
		return 0;
	}
	const double f = (double)u->done / (double)u->total;
	return f < 0 ? 0 : f > 1 ? 1 : f;
}

//! A download's bytes as "DONE / TOTAL UNIT" in @p out, in the unit that suits TOTAL (KB, MB, GB).
static inline void
pico4_updates_bytes(long long done, long long total, char *out, size_t size)
{
	if (total >= 1ll << 30) {
		snprintf(out, size, "%.1f / %.1f GB", done / 1073741824.0, total / 1073741824.0);
	} else if (total >= 1ll << 20) {
		snprintf(out, size, "%lld / %lld MB", done >> 20, total >> 20);
	} else {
		snprintf(out, size, "%lld / %lld KB", (done + 1023) >> 10, (total + 1023) >> 10);
	}
}

//! The state a step @p action shows from the moment its button is let go, before the updater says so itself.
static inline enum pico4_updates_state
pico4_updates_starting(const char *action)
{
	return strcmp(action, "download") == 0 ? PICO4_UPDATES_DOWNLOADING
	       : strcmp(action, "install") == 0 ? PICO4_UPDATES_INSTALLING
	                                         : PICO4_UPDATES_CHECKING;
}

/*!
 * Whether the page takes the status @p read, written at its time, after a step's button was let go
 * at @p pressed (seconds since 1970; 0: none): a status from before the press only once @p hold
 * seconds have passed since it, so the step shows at once and a step that never started shows the
 * old status again.
 */
static inline bool
pico4_updates_take(const struct pico4_updates *read, long long pressed, long long now, long long hold)
{
	return pressed == 0 || read->time >= pressed || now >= pressed + hold;
}

/*
 * The About page's versions: the image's version file (KEY=value lines, /usr/share/<prefix>/version)
 * and pacman's database of the image's packages (a folder NAME-VERSION-RELEASE for each).
 */

//! The value of @p key in KEY=value lines @p text into @p out; false without it.
static inline bool
pico4_about_value(const char *text, const char *key, char *out, size_t size)
{
	const size_t n = strlen(key);
	for (const char *p = text; p != NULL && *p != '\0'; p = strchr(p, '\n'), p = p != NULL ? p + 1 : NULL) {
		if (strncmp(p, key, n) == 0 && p[n] == '=') {
			const char *v = p + n + 1, *end = strchr(v, '\n');
			size_t len = end != NULL ? (size_t)(end - v) : strlen(v);
			if (len >= size) {
				len = size - 1;
			}
			memcpy(out, v, len);
			out[len] = '\0';
			return len > 0;
		}
	}
	return false;
}

/*!
 * The version of package @p name from a pacman database folder's entry @p entry ("NAME-VERSION-RELEASE"),
 * into @p out; false when the entry is another package's (a name that only starts like it).
 */
static inline bool
pico4_about_package(const char *entry, const char *name, char *out, size_t size)
{
	const size_t n = strlen(name);
	if (strncmp(entry, name, n) != 0 || entry[n] != '-') {
		return false;
	}
	// The name may hold dashes itself: what follows must be VERSION-RELEASE, with exactly one more dash.
	const char *version = entry + n + 1, *dash = strchr(version, '-');
	if (dash == NULL || dash == version || strchr(dash + 1, '-') != NULL || dash[1] == '\0') {
		return false;
	}
	snprintf(out, size, "%s", version);
	return true;
}
