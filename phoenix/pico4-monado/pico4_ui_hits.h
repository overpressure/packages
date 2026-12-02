// Copyright 2026, overpressure contributors.
// SPDX-License-Identifier: BSL-1.0
/*
 * Where a panel's controls are, as its last drawing put them (pico4_ui.hpp): each control registers
 * its box with an id while the page draws, so the laser's press, release and hover find exactly
 * what is on the panel, and a list that scrolls takes its rows along. Apart from drawing, for the
 * tests.
 */
#pragma once

#include <stdbool.h>

#define PICO4_HITS_MAX 96
#define PICO4_HIT_NONE (-1)

struct pico4_hit
{
	double x, y, w, h;
	int id;
};

struct pico4_hits
{
	struct pico4_hit box[PICO4_HITS_MAX];
	int count;
	//! The area a list's rows are cut to: a row outside it is not on the panel.
	double clip_y0, clip_y1;
};

static inline void
pico4_hits_clear(struct pico4_hits *h)
{
	h->count = 0;
	h->clip_y0 = -1e9;
	h->clip_y1 = 1e9;
}

//! Rows registered from now on count only between @p y0 and @p y1 (a list's window); -1e9, 1e9 again after it.
static inline void
pico4_hits_clip(struct pico4_hits *h, double y0, double y1)
{
	h->clip_y0 = y0;
	h->clip_y1 = y1;
}

//! Register the box (@p x, @p y, @p w, @p h) as control @p id, cut to the current clip; false when the panel is full.
static inline bool
pico4_hits_add(struct pico4_hits *h, int id, double x, double y, double w, double h_)
{
	double top = y > h->clip_y0 ? y : h->clip_y0, bottom = y + h_ < h->clip_y1 ? y + h_ : h->clip_y1;
	if (bottom <= top || w <= 0 || h->count >= PICO4_HITS_MAX) {
		return false;
	}
	struct pico4_hit *b = &h->box[h->count++];
	b->x = x;
	b->y = top;
	b->w = w;
	b->h = bottom - top;
	b->id = id;
	return true;
}

//! The control at (@p x, @p y): the last registered on top, as drawn; PICO4_HIT_NONE where there is none.
static inline int
pico4_hits_at(const struct pico4_hits *h, double x, double y)
{
	for (int i = h->count - 1; i >= 0; i--) {
		const struct pico4_hit *b = &h->box[i];
		if (x >= b->x && x < b->x + b->w && y >= b->y && y < b->y + b->h) {
			return b->id;
		}
	}
	return PICO4_HIT_NONE;
}

/*!
 * A list's first row after scrolling by @p delta rows (the thumbstick's step), from @p first, with
 * @p visible rows shown of @p count: it never runs past either end.
 */
static inline int
pico4_list_scroll(int first, int delta, int visible, int count)
{
	int last = count - visible;
	int to = first + delta;
	if (to > last) {
		to = last;
	}
	return to < 0 ? 0 : to;
}

/*!
 * Whole steps from SteamVR's smooth scrolling (VREvent_ScrollSmooth, the thumbstick held over a
 * panel): its deltas come each frame, 1.0 a wheel's notch (as gamescope takes them), and add up in
 * @p acc until a step is whole; the rest waits for the next. Turning back drops what the other way
 * had gathered. Positive is up, or left.
 */
static inline int
pico4_scroll_steps(float *acc, float delta)
{
	if ((delta > 0 && *acc < 0) || (delta < 0 && *acc > 0)) {
		*acc = 0;
	}
	*acc += delta;
	const int steps = (int)*acc; // toward zero
	*acc -= (float)steps;
	return steps;
}

//! The first row that shows @p row, from @p first, with @p visible rows shown of @p count: the chosen row in view.
static inline int
pico4_list_reveal(int first, int row, int visible, int count)
{
	if (row < first) {
		first = row;
	} else if (row >= first + visible) {
		first = row - visible + 1;
	}
	return pico4_list_scroll(first, 0, visible, count);
}
