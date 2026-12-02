// Copyright 2026, overpressure contributors.
// SPDX-License-Identifier: BSL-1.0
/*
 * Overpressure Settings' lens distance: PICO OS's range and its warning's gate, the slider's scale and
 * the presets (overpressure-settings.cpp), apart from SteamVR and drawing so that the tests can reach them.
 */
#pragma once

#include <stdbool.h>
#include <stdio.h>

/*
 * PICO OS's range (its settings' lens distance): 58 to 72 mm, closer than 62 only once the warning's box
 * is ticked, which closing the page clears. The motor stops by itself at 59.4 to 59.9 mm.
 */
#define PICO4_PANEL_MM_MIN 58.0
#define PICO4_PANEL_MM_CLOSE 62.0
#define PICO4_PANEL_MM_MAX 72.0
#define PICO4_PANEL_STEP_MM 0.5
#define PICO4_PANEL_PRESETS 4
#define PICO4_PANEL_HOLD_S 1.0 //!< Holding a preset this long stores the separation in it.

static inline double
pico4_panel_clamp(double mm)
{
	return mm < PICO4_PANEL_MM_MIN ? PICO4_PANEL_MM_MIN : mm > PICO4_PANEL_MM_MAX ? PICO4_PANEL_MM_MAX : mm;
}

/*!
 * Where a move from @p from to @p mm goes: within the range, and closer than 62 mm only when the warning's
 * box is @p confirmed. A move closer that would end below 62 stops at 62, or stays where the lenses are
 * when they are closer already; *@p refused says so (PICO OS shows its warning then). Wider always goes.
 */
static inline double
pico4_panel_gate(double from, double mm, bool confirmed, bool *refused)
{
	mm = pico4_panel_clamp(mm);
	*refused = !confirmed && mm < PICO4_PANEL_MM_CLOSE && mm < from;
	if (!*refused) {
		return mm;
	}
	return from > PICO4_PANEL_MM_CLOSE ? PICO4_PANEL_MM_CLOSE : from;
}

//! Whether the warning shows after a move to @p mm: from a refused one until the lenses go beyond 62 mm.
static inline bool
pico4_panel_warning_after(bool shown, bool refused, double mm)
{
	return refused || (shown && mm <= PICO4_PANEL_MM_CLOSE);
}

//! The slider's value at @p x on a slider from @p x0 to @p x1, in steps of 0.1 mm.
static inline double
pico4_panel_slider_mm(double x, double x0, double x1)
{
	double t = (x - x0) / (x1 - x0);
	int tenths = (int)(10 * (PICO4_PANEL_MM_MIN + t * (PICO4_PANEL_MM_MAX - PICO4_PANEL_MM_MIN)) + 0.5);
	return pico4_panel_clamp(tenths / 10.0);
}

//! Where @p mm lies on a slider from @p x0 to @p x1.
static inline double
pico4_panel_slider_x(double mm, double x0, double x1)
{
	double t = (pico4_panel_clamp(mm) - PICO4_PANEL_MM_MIN) / (PICO4_PANEL_MM_MAX - PICO4_PANEL_MM_MIN);
	return x0 + t * (x1 - x0);
}

//! One separation in mm per line; a line outside the range, or a missing one, is an empty preset (0).
static inline void
pico4_panel_presets_load(const char *path, double presets[PICO4_PANEL_PRESETS])
{
	FILE *f = fopen(path, "r");
	for (int i = 0; i < PICO4_PANEL_PRESETS; i++) {
		double mm = 0;
		presets[i] = f != NULL && fscanf(f, "%lf", &mm) == 1 && mm >= PICO4_PANEL_MM_MIN && mm <= PICO4_PANEL_MM_MAX ? mm : 0;
	}
	if (f != NULL) {
		fclose(f);
	}
}

static inline bool
pico4_panel_presets_save(const char *path, const double presets[PICO4_PANEL_PRESETS])
{
	FILE *f = fopen(path, "w");
	if (f == NULL) {
		return false;
	}
	for (int i = 0; i < PICO4_PANEL_PRESETS; i++) {
		fprintf(f, "%.2f\n", presets[i]);
	}
	return fclose(f) == 0;
}
