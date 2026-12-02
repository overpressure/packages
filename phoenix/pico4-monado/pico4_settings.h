// Copyright 2026, overpressure contributors.
// SPDX-License-Identifier: BSL-1.0
/*
 * Overpressure Settings' layout and decisions (overpressure-settings.cpp), apart from SteamVR and
 * drawing so that the tests can reach them: a menu on the left, the chosen page on the right. Its
 * pages are what the PICO 4 cannot do the Steam Frame's way: the lenses have no wheel
 * (pico4_lens_panel.h), SteamVR cannot pair its controllers, and its system updates come from
 * overpressure's updater (overpressure-update) rather than Valve's.
 */
#pragma once

#include "pico4_lens_panel.h"

#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

// The whole tab, in its pixels, y down; a page is PICO4_PANEL_W x PICO4_PANEL_H from its origin.
#define PICO4_SETTINGS_W 1100
#define PICO4_SETTINGS_H 620
#define PICO4_SETTINGS_MENU_W 300.0
#define PICO4_SETTINGS_PAGE_X 300.0
#define PICO4_SETTINGS_PAGE_Y 100.0
#define PICO4_SETTINGS_TITLE_Y 30.0 //!< the page's title, above its origin

enum pico4_settings_page
{
	PICO4_SETTINGS_NONE = -1,
	PICO4_SETTINGS_LENSES,
	PICO4_SETTINGS_CONTROLLERS,
	PICO4_SETTINGS_UPDATES,
	PICO4_SETTINGS_PAGES,
};

// The menu's entries.
#define PICO4_SETTINGS_ENTRY_X 16.0
#define PICO4_SETTINGS_ENTRY_W 268.0
#define PICO4_SETTINGS_ENTRY_Y 110.0
#define PICO4_SETTINGS_ENTRY_H 64.0
#define PICO4_SETTINGS_ENTRY_STEP 76.0

//! The menu's entry at (@p x, @p y) of the tab.
static inline enum pico4_settings_page
pico4_settings_menu_hit(double x, double y)
{
	if (x < PICO4_SETTINGS_ENTRY_X || x >= PICO4_SETTINGS_ENTRY_X + PICO4_SETTINGS_ENTRY_W || y < PICO4_SETTINGS_ENTRY_Y) {
		return PICO4_SETTINGS_NONE;
	}
	const int i = (int)((y - PICO4_SETTINGS_ENTRY_Y) / PICO4_SETTINGS_ENTRY_STEP);
	const double inside = y - PICO4_SETTINGS_ENTRY_Y - i * PICO4_SETTINGS_ENTRY_STEP;
	return i < PICO4_SETTINGS_PAGES && inside < PICO4_SETTINGS_ENTRY_H ? (enum pico4_settings_page)i : PICO4_SETTINGS_NONE;
}

// The controllers' page, in the page's pixels from its 30 px margin: a row for each hand with its
// Pair button, the instructions under them, and on the panel in front of the wearer a Close button.
#define PICO4_CONTROLLERS_MARGIN 30.0
#define PICO4_CONTROLLERS_W (PICO4_PANEL_W - 2 * PICO4_CONTROLLERS_MARGIN)
#define PICO4_CONTROLLERS_ROW_Y 0.0
#define PICO4_CONTROLLERS_ROW_H 84.0
#define PICO4_CONTROLLERS_ROW_STEP 100.0
#define PICO4_CONTROLLERS_PAIR_X 548.0
#define PICO4_CONTROLLERS_PAIR_W 180.0
#define PICO4_CONTROLLERS_PAIR_INSET 12.0
#define PICO4_CONTROLLERS_TEXT_Y 220.0
#define PICO4_CONTROLLERS_CLOSE_Y 410.0
#define PICO4_CONTROLLERS_CLOSE_H 70.0

enum pico4_controllers_widget
{
	PICO4_CONTROLLERS_NONE = -1,
	PICO4_CONTROLLERS_PAIR_LEFT,
	PICO4_CONTROLLERS_PAIR_RIGHT,
	PICO4_CONTROLLERS_CLOSE,
};

/*!
 * The widget at (@p x, @p y) of the controllers' page: a hand's Pair button only where it is
 * shown (that controller missing, no pairing running), Close only on the panel in front.
 */
static inline enum pico4_controllers_widget
pico4_controllers_hit(double x, double y, bool pair_left, bool pair_right, bool close)
{
	if (x < PICO4_CONTROLLERS_PAIR_X || x >= PICO4_CONTROLLERS_PAIR_X + PICO4_CONTROLLERS_PAIR_W) {
		return PICO4_CONTROLLERS_NONE;
	}
	for (int hand = 0; hand < 2; hand++) {
		const double top = PICO4_CONTROLLERS_ROW_Y + hand * PICO4_CONTROLLERS_ROW_STEP + PICO4_CONTROLLERS_PAIR_INSET;
		if ((hand == 0 ? pair_left : pair_right) && y >= top && y < top + PICO4_CONTROLLERS_ROW_H - 2 * PICO4_CONTROLLERS_PAIR_INSET) {
			return hand == 0 ? PICO4_CONTROLLERS_PAIR_LEFT : PICO4_CONTROLLERS_PAIR_RIGHT;
		}
	}
	if (close && y >= PICO4_CONTROLLERS_CLOSE_Y && y < PICO4_CONTROLLERS_CLOSE_Y + PICO4_CONTROLLERS_CLOSE_H) {
		return PICO4_CONTROLLERS_CLOSE;
	}
	return PICO4_CONTROLLERS_NONE;
}

/*!
 * Whether the controllers' panel comes up in front of the wearer with the station listening
 * hands-free: no controller connected (as far as the driver said) and no pairing running, the
 * setup over (it pairs itself while it runs) and the controllers given @p wait_s since the start
 * to reconnect by themselves.
 */
static inline bool
pico4_settings_rescue(bool setup_pending, bool known, bool left, bool right, int pairing, double since_start, double wait_s)
{
	return !setup_pending && known && !left && !right && pairing == 0 && since_start >= wait_s;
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

// The page, in the page's pixels from its 30 px margin: the text from the top, a download's bar,
// and the button at the bottom right.
#define PICO4_UPDATES_MARGIN 30.0
#define PICO4_UPDATES_W (PICO4_PANEL_W - 2 * PICO4_UPDATES_MARGIN)
#define PICO4_UPDATES_BUTTON_W 330.0
#define PICO4_UPDATES_BUTTON_H 70.0
#define PICO4_UPDATES_BUTTON_X (PICO4_UPDATES_W - PICO4_UPDATES_BUTTON_W)
#define PICO4_UPDATES_BUTTON_Y 400.0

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

//! Whether (@p x, @p y) of the updates' page is on its button, where it is @p shown.
static inline bool
pico4_updates_hit(double x, double y, bool shown)
{
	return shown && x >= PICO4_UPDATES_BUTTON_X && x < PICO4_UPDATES_BUTTON_X + PICO4_UPDATES_BUTTON_W &&
	       y >= PICO4_UPDATES_BUTTON_Y && y < PICO4_UPDATES_BUTTON_Y + PICO4_UPDATES_BUTTON_H;
}
