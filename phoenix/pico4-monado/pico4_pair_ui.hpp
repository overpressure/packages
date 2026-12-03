// Copyright 2026, overpressure contributors.
// SPDX-License-Identifier: BSL-1.0
/*
 * Pairing a controller, as the setup's first step and Overpressure Settings' panel in front of the
 * wearer show it: nothing to point at, since no controller can yet. The station listens by itself;
 * the page says which hand, which two buttons (as icon chips) and for how long it listens, in large
 * type that reads through lenses not yet set, and as few words as possible (no language is chosen
 * yet in the setup).
 */
#pragma once

#include "pico4_pairing.h"
#include "pico4_panels.hpp"
#include "pico4_ui.hpp"

namespace pico4_pair_ui {

using namespace pico4_ui;

//! "m:ss" of @p seconds.
inline std::string
clock_text(int seconds)
{
	char out[16];
	snprintf(out, sizeof(out), "%d:%02d", seconds / 60, seconds % 60);
	return out;
}

struct Pairing
{
	bool known = false;      //!< the driver said where the controllers are
	bool left = false, right = false;
	int pairing = 0;         //!< the hand the station listens for: 1 left, 2 right
	double listen_left = 0;  //!< seconds it keeps listening
	std::string message;     //!< a failure, in red where the page's words are
};

//! The left and right pills on the top bar's right, as the driver reports them; returns their width.
inline double
hand_pills(cairo_t *c, const Frame &f, const pico4_panels::Texts &t, const Pairing &p)
{
	const double mid = kTopbarH / 2;
	double x = f.w - 32;
	x -= pill(c, t.our("hand_right"), x, mid, p.right ? kGood : kNeutral, true) + 12;
	x -= pill(c, t.our("hand_left"), x, mid, p.left ? kGood : kNeutral, true);
	return f.w - 32 - x;
}

/*!
 * The page below the top bar: both connected (a tick), or the hand to pair with its two buttons
 * and the listening's time, in the middle of the room between the top bar and the bottom (or the
 * footer, with @p with_footer).
 */
inline void
content(cairo_t *c, const Frame &f, const pico4_panels::Texts &t, const Pairing &p, bool with_footer,
        bool next_lenses)
{
	const double w = f.w, bottom = with_footer ? f.h - kFooterH : f.h;
	const double block = p.left && p.right ? (next_lenses ? 256 : 212) : 324; // what each draws below its top
	const double top = std::max(kTopbarH + 24, kTopbarH + (bottom - kTopbarH - block) / 2);
	if (p.left && p.right) {
		const double s = 104;
		chip(c, kCheck, (w - s) / 2, top + 24, s, kGoodBg, kGoodText, true);
		set(c, kText);
		pico4_text::draw(c, t.our("pair_both"), 48, top + 160, w - 96, kH1, true, pico4_text::kCenter);
		if (next_lenses) {
			set(c, kMuted);
			pico4_text::draw(c, t.our("pair_next"), 48, top + 222, w - 96, kBody, false, pico4_text::kCenter);
		}
		return;
	}
	const int hand = p.pairing != 0 ? p.pairing : (p.left ? 2 : 1);
	set(c, kText);
	pico4_text::draw(c, t.our(hand == 1 ? "pair_title_left" : "pair_title_right"), 48, top, w - 96, kH1, true,
	                 pico4_text::kCenter);
	set(c, kMuted);
	pico4_text::draw(c, t.our("pair_hold"), 48, top + 62, w - 96, kBody, false, pico4_text::kCenter);
	// The two buttons as chips with their names, a plus between them.
	const double chip_s = 96, gap = 150, keys_y = top + 124, cx = w / 2;
	const double lx = cx - gap / 2 - chip_s, rx = cx + gap / 2;
	chip(c, kTrigger, lx, keys_y, chip_s, kSurface, kOrange);
	chip(c, kButtonIcon, rx, keys_y, chip_s, kSurface, kOrange);
	set(c, kMuted);
	pico4_text::draw(c, "+", cx - 30, keys_y + chip_s / 2 - 26, 60, 40, false, pico4_text::kCenter);
	set(c, kText);
	pico4_text::draw(c, t.our("key_trigger"), lx - 60, keys_y + chip_s + 12, chip_s + 120, kButtonText, true,
	                 pico4_text::kCenter);
	pico4_text::draw(c, t.our("key_pico"), rx - 60, keys_y + chip_s + 12, chip_s + 120, kButtonText, true,
	                 pico4_text::kCenter);
	// Listening, and for how long; or why it does not.
	const double row_y = keys_y + chip_s + 72, row_w = 560, rx0 = (w - row_w) / 2;
	if (!p.message.empty()) {
		set(c, kBadText);
		pico4_text::draw(c, p.message, 48, row_y, w - 96, kSmall, false, pico4_text::kCenter);
	} else if (p.pairing != 0) {
		spinner(c, rx0 + 16, row_y + 16, 14, f.now);
		const std::string listening = t.our("listening");
		const double lw = text_width(c, listening, kSmall, false);
		line_mid(c, listening, rx0 + 44, row_y + 16, lw + 4, kSmall, false, kMuted);
		const double bx = rx0 + 44 + lw + 20, bw = row_w - (bx - rx0) - 72;
		bar(c, bx, row_y + 11, bw, p.listen_left / PICO4_PAIRING_LISTEN_S, f.now);
		line_mid(c, clock_text((int)std::ceil(p.listen_left)), bx + bw + 16, row_y + 16, 64, kSmall, false, kText);
	} else if (!p.known) {
		spinner(c, w / 2, row_y + 16, 14, f.now);
	}
}

} // namespace pico4_pair_ui
