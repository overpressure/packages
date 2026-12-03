// Copyright 2026, overpressure contributors.
// SPDX-License-Identifier: BSL-1.0
/*
 * The panels' look (the setup and Overpressure Settings), after the overpressure client's: its colour
 * tokens and its layout (a top bar with the way back, one column of grouped cards, rows that name a
 * thing with its control on the right, tiles, pills), its sizes about 1.85 times for a panel at arm's
 * length, and line icons drawn for overpressure on a 24 px grid. Every control registers where it is
 * (pico4_ui_hits.h) and shows the laser's hover.
 */
#pragma once

#include "pico4_overlay.hpp"
#include "pico4_text.hpp"
#include "pico4_ui_hits.h"

#include <librsvg/rsvg.h>

#include <cmath>
#include <cstdlib>
#include <cstring>
#include <string>

namespace pico4_ui {

// -- Tokens: the client's (app.css, dark) ------------------------------------------------------------

struct Rgb
{
	double r, g, b;
};

constexpr Rgb
hex(unsigned v)
{
	return {((v >> 16) & 0xff) / 255.0, ((v >> 8) & 0xff) / 255.0, (v & 0xff) / 255.0};
}

constexpr Rgb kBg = hex(0x181a1f), kPanel = hex(0x202329), kSurface = hex(0x25282f), kLine = hex(0x343840);
constexpr Rgb kText = hex(0xe9eaed), kMuted = hex(0xa0a6b1), kBlue = hex(0x77a2ff), kHover = hex(0x292e37);
constexpr Rgb kInset = hex(0x14161a), kSelected = hex(0x26354f), kTrack = hex(0x3b4048), kButton = hex(0x353941);
constexpr Rgb kButtonHover = hex(0x414650), kPrimary = hex(0x346bdc), kPrimaryHover = hex(0x447cf0);
constexpr Rgb kPillBg = hex(0x373c44), kPillText = hex(0xd2d7de), kGoodBg = hex(0x203d32), kGoodText = hex(0x8ce4b5);
constexpr Rgb kUpdateBg = hex(0x483725), kUpdateText = hex(0xffc084), kUpdateLine = hex(0x7a5a35);
constexpr Rgb kBlueBg = hex(0x2c3e60), kBlueText = hex(0xb7ceff), kGreen = hex(0x44ce93), kOrange = hex(0xffb56b);
constexpr Rgb kWarnBg = hex(0x332a23), kWarnLine = hex(0x66513d), kWarnText = hex(0xe0c3a6), kWarnHeading = hex(0xffd09c);
constexpr Rgb kBadBg = hex(0x3a2326), kBadText = hex(0xffc9c4), kWhite = hex(0xffffff);
constexpr Rgb kScrollThumb = hex(0x5c6370);

// Sizes, in the panel's pixels.
constexpr double kTopbarH = 80, kFooterH = 104, kSide = 48, kTopPad = 32;
constexpr double kButtonH = 72, kButtonR = 14, kGroupR = 22, kRowH = 80, kTileR = 22;
constexpr double kH1 = 40, kBody = 26, kSmall = 22, kLabel = 18, kTopText = 26, kButtonText = 24;

inline void
set(cairo_t *c, Rgb k, double alpha = 1)
{
	cairo_set_source_rgba(c, k.r, k.g, k.b, alpha);
}

inline void
fill_box(cairo_t *c, double x, double y, double w, double h, double r, Rgb k, double alpha = 1)
{
	pico4_overlay::rounded(c, x, y, w, h, r);
	set(c, k, alpha);
	cairo_fill(c);
}

//! The laser's hover around a control: the client's focus ring.
inline void
hover_ring(cairo_t *c, double x, double y, double w, double h, double r)
{
	pico4_overlay::rounded(c, x - 4, y - 4, w + 8, h + 8, r + 4);
	set(c, kBlue, 0.32);
	cairo_set_line_width(c, 4);
	cairo_stroke(c);
}

// -- Icons --------------------------------------------------------------------------------------------

/*
 * The line icons, as path data on a 24 px grid, 2 px clear of its edge: one stroke, round ends
 * (out/drafts' contact sheet is where they were drawn and compared).
 */
enum Icon
{
	kRight, kLeft, kUp, kCheck, kDownload, kInfo, kAlert, kRefresh, kLock, kEye, kWifi, kController, kLenses,
	kStick, kStickV, kTrigger, kButtonIcon, kPlay, kMinus, kPlus, kIcons,
};

inline const char *
icon_path(Icon i)
{
	static const char *const paths[kIcons] = {
	    "M9 5l7 7-7 7",
	    "M15 5l-7 7 7 7",
	    "M12 19V5M6 11l6-6 6 6",
	    "M4.5 12.5l5 5 10-10",
	    "M12 4v11M7 10l5 5 5-5M5 20h14",
	    "M12 3a9 9 0 1 0 0 18 9 9 0 0 0 0-18ZM12 11v6M12 7.5v.01",
	    "M12 3a9 9 0 1 0 0 18 9 9 0 0 0 0-18ZM12 7.5V13M12 16.5v.01",
	    "M20 12A8 8 0 1 1 17.66 6.34M20 3.5V8h-4.5",
	    "M6 11h12v9H6ZM8.5 11V8a3.5 3.5 0 0 1 7 0v3",
	    "M2.5 12C4.6 7.8 8 5.8 12 5.8s7.4 2 9.5 6.2c-2.1 4.2-5.5 6.2-9.5 6.2S4.6 16.2 2.5 12ZM12 9.5a2.5 2.5 0 1 0 0 5 2.5 2.5 0 0 0 0-5Z",
	    "M2.5 9.5a14 14 0 0 1 19 0M5.5 13a9.5 9.5 0 0 1 13 0M8.8 16.3a4.6 4.6 0 0 1 6.4 0M12 19.8v.01",
	    "M7.5 7h9a4.5 4.5 0 0 1 4.5 4.5v3.2a3.3 3.3 0 0 1-5.9 2L13.7 15h-3.4l-1.4 1.7a3.3 3.3 0 0 1-5.9-2v-3.2A4.5 4.5 0 0 1 7.5 7ZM7.5 9.5v3.5M5.75 11.25h3.5M15.5 10.5v.01M17.5 12.5v.01",
	    "M6.5 5a4 4 0 1 0 0 8 4 4 0 0 0 0-8ZM17.5 5a4 4 0 1 0 0 8 4 4 0 0 0 0-8ZM10.5 9h3M4 19h16M6.5 16.5 4 19l2.5 2.5M17.5 16.5 20 19l-2.5 2.5",
	    "M12 3a9 9 0 1 0 0 18 9 9 0 0 0 0-18ZM9.5 9 6.5 12l3 3M14.5 9l3 3-3 3",
	    "M12 3a9 9 0 1 0 0 18 9 9 0 0 0 0-18ZM9 9.5l3-3 3 3M9 14.5l3 3 3-3",
	    "M4 5h16M8.5 5c0 6.5 2.5 11.5 7.5 14.5h1.5c-3.2-3.4-4.8-8.2-5-14.5",
	    "M12 4a8 8 0 1 0 0 16 8 8 0 0 0 0-16ZM12 9a3 3 0 1 0 0 6 3 3 0 0 0 0-6Z",
	    "M8 5.5v13l10.5-6.5Z",
	    "M5 12h14",
	    "M12 5v14M5 12h14",
	};
	return paths[i];
}

//! The next number of path data at @p p (spaces and commas skipped); false at a command or the end.
inline bool
path_number(const char *&p, double *out)
{
	while (*p == ' ' || *p == ',') {
		p++;
	}
	if (!(*p == '-' || *p == '.' || (*p >= '0' && *p <= '9'))) {
		return false;
	}
	char *end;
	*out = strtod(p, &end);
	if (end == p) {
		return false;
	}
	p = end;
	return true;
}

//! An arc flag (0 or 1), which path data may write with no space after it.
inline bool
path_flag(const char *&p, double *out)
{
	while (*p == ' ' || *p == ',') {
		p++;
	}
	if (*p != '0' && *p != '1') {
		return false;
	}
	*out = *p == '1';
	p++;
	return true;
}

//! SVG's elliptical arc from the current point (@p x0, @p y0), as a circle's (the icons' arcs all are).
inline void
path_arc(cairo_t *c, double x0, double y0, double r, double large, double sweep, double x, double y)
{
	const double dx = (x0 - x) / 2, dy = (y0 - y) / 2, d2 = dx * dx + dy * dy;
	if (d2 < 1e-12 || r <= 0) {
		cairo_line_to(c, x, y);
		return;
	}
	if (r * r < d2) {
		r = std::sqrt(d2); // too small to reach: scaled up, as SVG does
	}
	const double k = std::sqrt(std::max(0.0, r * r - d2) / d2) * (large == sweep ? -1 : 1);
	const double cx = k * dy + (x0 + x) / 2, cy = -k * dx + (y0 + y) / 2;
	const double a0 = std::atan2(y0 - cy, x0 - cx), a1 = std::atan2(y - cy, x - cx);
	if (sweep != 0) {
		cairo_arc(c, cx, cy, r, a0, a1);
	} else {
		cairo_arc_negative(c, cx, cy, r, a0, a1);
	}
}

//! Path data @p d (M L H V C S A Z, absolute and relative) as cairo's current path.
inline void
path(cairo_t *c, const char *d)
{
	double x = 0, y = 0, sx = 0, sy = 0, cx2 = 0, cy2 = 0;
	char cmd = 0, prev = 0;
	const char *p = d;
	while (*p != '\0') {
		while (*p == ' ' || *p == ',') {
			p++;
		}
		if (*p == '\0') {
			break;
		}
		if ((*p >= 'A' && *p <= 'Z') || (*p >= 'a' && *p <= 'z')) {
			cmd = *p++;
		}
		const bool rel = cmd >= 'a';
		const double ox = rel ? x : 0, oy = rel ? y : 0;
		double v[7];
		switch (cmd | 0x20) {
		case 'm':
			if (!path_number(p, &v[0]) || !path_number(p, &v[1])) {
				return;
			}
			x = ox + v[0], y = oy + v[1], sx = x, sy = y;
			cairo_move_to(c, x, y);
			cmd = rel ? 'l' : 'L'; // more pairs are lines
			break;
		case 'l':
			if (!path_number(p, &v[0]) || !path_number(p, &v[1])) {
				return;
			}
			x = ox + v[0], y = oy + v[1];
			cairo_line_to(c, x, y);
			break;
		case 'h':
			if (!path_number(p, &v[0])) {
				return;
			}
			x = ox + v[0];
			cairo_line_to(c, x, y);
			break;
		case 'v':
			if (!path_number(p, &v[0])) {
				return;
			}
			y = oy + v[0];
			cairo_line_to(c, x, y);
			break;
		case 'c':
			for (int i = 0; i < 6; i++) {
				if (!path_number(p, &v[i])) {
					return;
				}
			}
			cairo_curve_to(c, ox + v[0], oy + v[1], ox + v[2], oy + v[3], ox + v[4], oy + v[5]);
			cx2 = ox + v[2], cy2 = oy + v[3], x = ox + v[4], y = oy + v[5];
			break;
		case 's': {
			for (int i = 0; i < 4; i++) {
				if (!path_number(p, &v[i])) {
					return;
				}
			}
			const bool smooth = (prev | 0x20) == 'c' || (prev | 0x20) == 's';
			const double c1x = smooth ? 2 * x - cx2 : x, c1y = smooth ? 2 * y - cy2 : y;
			cairo_curve_to(c, c1x, c1y, ox + v[0], oy + v[1], ox + v[2], oy + v[3]);
			cx2 = ox + v[0], cy2 = oy + v[1], x = ox + v[2], y = oy + v[3];
			break;
		}
		case 'a':
			if (!path_number(p, &v[0]) || !path_number(p, &v[1]) || !path_number(p, &v[2]) || !path_flag(p, &v[3]) ||
			    !path_flag(p, &v[4]) || !path_number(p, &v[5]) || !path_number(p, &v[6])) {
				return;
			}
			path_arc(c, x, y, v[0], v[3], v[4], ox + v[5], oy + v[6]);
			x = ox + v[5], y = oy + v[6];
			break;
		case 'z':
			cairo_close_path(c);
			x = sx, y = sy;
			break;
		default: return; // not path data
		}
		prev = cmd;
	}
}

/*!
 * Icon @p i, @p size px square, its top left at (@p x, @p y), in @p colour. A mirrored page turns only
 * the arrows that point a way (back, on); the others show things and keep their side.
 */
inline void
icon(cairo_t *c, Icon i, double x, double y, double size, Rgb colour)
{
	cairo_save(c);
	cairo_new_path(c);
	if (i != kRight && i != kLeft) {
		pico4_text::unmirror(c, x, size);
	}
	cairo_translate(c, x, y);
	cairo_scale(c, size / 24.0, size / 24.0);
	path(c, icon_path(i));
	cairo_restore(c);
	set(c, colour);
	cairo_set_line_width(c, 1.8 * size / 24.0 * (size < 32 ? 1.1 : 1.0));
	cairo_set_line_cap(c, CAIRO_LINE_CAP_ROUND);
	cairo_set_line_join(c, CAIRO_LINE_JOIN_ROUND);
	cairo_stroke(c);
	cairo_new_path(c);
}

// -- Text ----------------------------------------------------------------------------------------------

//! @p text's width at @p size (one line).
inline double
text_width(cairo_t *c, const std::string &text, double size, bool bold)
{
	cairo_save(c);
	pico4_text::unmirror(c, 0, 0); // measured as drawn, the right way round
	PangoLayout *layout = pango_cairo_create_layout(c);
	PangoFontDescription *font = pango_font_description_from_string(pico4_text::kFamilies);
	pango_font_description_set_absolute_size(font, size * PANGO_SCALE);
	pango_font_description_set_weight(font, bold ? PANGO_WEIGHT_BOLD : PANGO_WEIGHT_NORMAL); // as drawn
	pango_layout_set_font_description(layout, font);
	pango_layout_set_text(layout, text.c_str(), -1);
	int w, h;
	pango_layout_get_pixel_size(layout, &w, &h);
	pango_font_description_free(font);
	g_object_unref(layout);
	cairo_restore(c);
	return w;
}

//! One line of @p text vertically centred on @p mid, cut to @p width.
inline void
line_mid(cairo_t *c, const std::string &text, double x, double mid, double width, double size, bool bold, Rgb colour)
{
	set(c, colour);
	pico4_text::line(c, text, x, mid - size * 0.62, width, size, bold);
}

// -- The page's frame ------------------------------------------------------------------------------

struct Frame
{
	double w, h;
	struct pico4_hits *hits;
	int hover = PICO4_HIT_NONE;   //!< the control under the laser
	int pressed = PICO4_HIT_NONE; //!< the control held down
	double now = 0;               //!< for what moves (spinners, the caret)
};

//! The panel's corners, rounded as the client's window's.
constexpr double kPanelR = 32;

/*!
 * The panel's background, its corners round: outside them the panel is clear (SteamVR blends the
 * texture's alpha), and all that is drawn after stays inside (the clip stays until the end). With
 * @p rtl (a right-to-left language) all that is drawn after is mirrored: the pages lay out once, and
 * the laser's x is mirrored as well (mirror_x).
 */
inline void
background(cairo_t *c, const Frame &f, bool rtl = false)
{
	cairo_set_operator(c, CAIRO_OPERATOR_CLEAR);
	cairo_paint(c);
	cairo_set_operator(c, CAIRO_OPERATOR_OVER);
	pico4_overlay::rounded(c, 0, 0, f.w, f.h, kPanelR);
	cairo_clip(c);
	set(c, kBg);
	cairo_paint(c);
	if (rtl) {
		cairo_translate(c, f.w, 0);
		cairo_scale(c, -1, 1);
	}
}

//! The laser's @p x on a panel @p w wide, where the page laid out left to right has it.
inline double
mirror_x(double x, double w, bool rtl)
{
	return rtl ? w - x : x;
}

/*!
 * The top bar: with @p back_id a way back (an arrow), @p crumb before the @p title ("Overpressure
 * Settings › Updates"), @p hint on the right with its icon, and the setup's progress (0 to 1, -1
 * none) as a line under it. @p reserve keeps room on the right for what the page draws there itself.
 */
inline void
topbar(cairo_t *c, const Frame &f, const std::string &title, const std::string &crumb, int back_id, Icon hint_icon,
       const std::string &hint, double progress = -1, double reserve = 0)
{
	set(c, kLine);
	cairo_rectangle(c, 0, kTopbarH - 1, f.w, 1);
	cairo_fill(c);
	if (progress >= 0) {
		set(c, kPrimary);
		cairo_rectangle(c, 0, kTopbarH - 3, f.w * std::min(1.0, progress), 3);
		cairo_fill(c);
	}
	double x = 32;
	const double mid = kTopbarH / 2;
	if (back_id != PICO4_HIT_NONE) {
		const double s = 56, bx = 20, by = mid - s / 2;
		if (f.hover == back_id || f.pressed == back_id) {
			fill_box(c, bx, by, s, s, 12, kHover);
		}
		icon(c, kLeft, bx + 14, by + 14, 28, f.hover == back_id ? kText : kMuted);
		pico4_hits_add(f.hits, back_id, bx - 8, 0, s + 16, kTopbarH);
		x = bx + s + 12;
	}
	const double right = f.w - 32 - reserve;
	double hint_w = 0;
	if (!hint.empty()) {
		hint_w = text_width(c, hint, kSmall, false);
		const double hx = right - hint_w;
		line_mid(c, hint, hx, mid, hint_w + 2, kSmall, false, kMuted);
		if (hint_icon != kIcons) {
			icon(c, hint_icon, hx - 36, mid - 13, 26, kMuted);
			hint_w += 36;
		}
		hint_w += 24;
	}
	const double room = right - hint_w - x;
	if (!crumb.empty()) {
		const double cw = std::min(text_width(c, crumb, kTopText, false), room * 0.6);
		line_mid(c, crumb, x, mid, cw + 2, kTopText, false, kMuted);
		x += cw + 14;
		line_mid(c, "\xE2\x80\xBA", x, mid, 20, kTopText, false, kMuted); // ›
		x += 26;
	}
	line_mid(c, title, x, mid, right - hint_w - x, kTopText, true, kText);
}

//! The footer's line over its row of buttons.
inline void
footer(cairo_t *c, const Frame &f)
{
	set(c, kLine);
	cairo_rectangle(c, 0, f.h - kFooterH, f.w, 1);
	cairo_fill(c);
}

//! The footer's buttons' top.
inline double
footer_y(const Frame &f)
{
	return f.h - kFooterH + (kFooterH - kButtonH) / 2;
}

// -- Controls -------------------------------------------------------------------------------------------

enum Kind
{
	kSecondary,
	kPrimaryKind,
	kGhost,
	kUpdate,
};

/*!
 * A button: @p label with an icon before it (@p lead) or after it (@p trail), kIcons for none;
 * @p w 0: as wide as its content. Returns its width. A disabled one shows dimmed and is not a control.
 */
inline double
button(cairo_t *c, const Frame &f, int id, double x, double y, double w, const std::string &label, Kind kind,
       Icon lead = kIcons, Icon trail = kIcons, bool enabled = true, double h = kButtonH)
{
	const double isz = 28, gap = 12;
	const double tw = label.empty() ? 0 : text_width(c, label, kButtonText, true);
	const double content = tw + (lead != kIcons ? isz + (tw > 0 ? gap : 0) : 0) + (trail != kIcons ? isz + gap : 0);
	if (w <= 0) {
		w = content + (label.empty() ? 0 : 64) + (label.empty() ? h - isz : 0);
	}
	const bool hover = enabled && (f.hover == id || f.pressed == id);
	Rgb back = kButton, ink = kText;
	switch (kind) {
	case kPrimaryKind:
		back = hover ? kPrimaryHover : kPrimary;
		ink = kWhite;
		break;
	case kGhost:
		back = kHover;
		ink = hover ? kText : kMuted;
		break;
	case kUpdate:
		back = kUpdateBg;
		ink = kUpdateText;
		break;
	default: back = hover ? kButtonHover : kButton; break;
	}
	const double alpha = enabled ? 1 : 0.45;
	if (kind != kGhost || hover) {
		fill_box(c, x, y, w, h, kButtonR, back, alpha);
	}
	if (kind == kSecondary || kind == kUpdate) {
		pico4_overlay::rounded(c, x + 0.5, y + 0.5, w - 1, h - 1, kButtonR);
		set(c, kind == kUpdate ? kUpdateLine : kLine, alpha);
		cairo_set_line_width(c, 1);
		cairo_stroke(c);
	}
	if (hover && kind != kGhost) {
		hover_ring(c, x, y, w, h, kButtonR);
	}
	double cx = x + (w - content) / 2;
	const Rgb dim = {ink.r * alpha + kBg.r * (1 - alpha), ink.g * alpha + kBg.g * (1 - alpha), ink.b * alpha + kBg.b * (1 - alpha)};
	if (lead != kIcons) {
		icon(c, lead, cx, y + (h - isz) / 2, isz, dim);
		cx += isz + (tw > 0 ? gap : 0);
	}
	if (tw > 0) {
		line_mid(c, label, cx, y + h / 2, tw + 4, kButtonText, true, dim);
		cx += tw + gap;
	}
	if (trail != kIcons) {
		icon(c, trail, cx, y + (h - isz) / 2, isz, dim);
	}
	if (enabled) {
		pico4_hits_add(f.hits, id, x, y, w, h);
	}
	return w;
}

//! A grouped card's box.
inline void
group(cairo_t *c, double x, double y, double w, double h)
{
	fill_box(c, x, y, w, h, kGroupR, kPanel);
}

//! A group's label (uppercase, as the client's), at (@p x, @p y); returns its height with the gap under it.
inline double
group_label(cairo_t *c, const std::string &text, double x, double y, double w)
{
	std::string upper;
	gchar *u = g_utf8_strup(text.c_str(), -1);
	upper = u;
	g_free(u);
	set(c, kMuted);
	const bool rtl_page = pico4_text::mirrored(c);
	cairo_save(c);
	pico4_text::unmirror(c, x, w);
	PangoLayout *layout = pango_cairo_create_layout(c);
	PangoFontDescription *font = pango_font_description_from_string(pico4_text::kFamilies);
	pango_font_description_set_absolute_size(font, kLabel * PANGO_SCALE);
	pango_font_description_set_weight(font, PANGO_WEIGHT_SEMIBOLD);
	pango_layout_set_font_description(layout, font);
	pango_layout_set_width(layout, (int)(w * PANGO_SCALE));
	pango_layout_set_ellipsize(layout, PANGO_ELLIPSIZE_END);
	PangoAttrList *attrs = pango_attr_list_new();
	pango_attr_list_insert(attrs, pango_attr_letter_spacing_new((int)(kLabel * 0.06 * PANGO_SCALE)));
	pango_layout_set_attributes(layout, attrs);
	pango_layout_set_text(layout, upper.c_str(), -1);
	pico4_text::start_side(layout, rtl_page, true, pico4_text::kStart);
	cairo_move_to(c, x, y);
	pango_cairo_show_layout(c, layout);
	pico4_text::note(c, layout, x, y, upper);
	pango_attr_list_unref(attrs);
	pango_font_description_free(font);
	g_object_unref(layout);
	cairo_restore(c);
	return kLabel * 1.4 + 8;
}

//! The line between two rows of a group.
inline void
row_line(cairo_t *c, double x, double y, double w)
{
	set(c, kLine);
	cairo_rectangle(c, x, y, w, 1);
	cairo_fill(c);
}

enum Tone
{
	kNeutral,
	kGood,
	kInfoTone,
	kWarn,
};

//! A pill with @p text (with a dot before it for kGood), its left at @p x, centred on @p mid; returns its width.
inline double
pill(cairo_t *c, const std::string &text, double x, double mid, Tone tone, bool right_aligned = false)
{
	const double size = 20, pad = 14, dot = tone == kGood ? 18 : 0;
	const double tw = text_width(c, text, size, true), w = tw + 2 * pad + dot, h = 36;
	if (right_aligned) {
		x -= w;
	}
	const Rgb back = tone == kGood ? kGoodBg : tone == kInfoTone ? kBlueBg : tone == kWarn ? kUpdateBg : kPillBg;
	const Rgb ink = tone == kGood ? kGoodText : tone == kInfoTone ? kBlueText : tone == kWarn ? kUpdateText : kPillText;
	fill_box(c, x, mid - h / 2, w, h, h / 2, back);
	if (dot > 0) {
		cairo_arc(c, x + pad + 5, mid, 5, 0, 2 * M_PI);
		set(c, ink);
		cairo_fill(c);
	}
	line_mid(c, text, x + pad + dot, mid, tw + 2, size, true, ink); // its own width: a right-to-left one starts right
	return w;
}

//! An icon chip: a square (or round) tile with @p i in it.
inline void
chip(cairo_t *c, Icon i, double x, double y, double size, Rgb back, Rgb ink, bool round = false)
{
	if (round) {
		cairo_arc(c, x + size / 2, y + size / 2, size / 2, 0, 2 * M_PI);
		set(c, back);
		cairo_fill(c);
	} else {
		fill_box(c, x, y, size, size, size / 4, back);
	}
	const double s = size * 0.46;
	icon(c, i, x + (size - s) / 2, y + (size - s) / 2, s, ink);
}

//! A spinner: an arc turning once in 0.9 s around (@p x, @p y).
inline void
spinner(cairo_t *c, double x, double y, double r, double now, Rgb ink = kBlue)
{
	cairo_new_path(c);
	cairo_set_line_width(c, std::max(3.0, r / 4.5));
	cairo_set_line_cap(c, CAIRO_LINE_CAP_ROUND);
	set(c, kTrack);
	cairo_arc(c, x, y, r, 0, 2 * M_PI);
	cairo_stroke(c);
	const double a = std::fmod(now / 0.9, 1.0) * 2 * M_PI;
	set(c, ink);
	cairo_arc(c, x, y, r, a, a + 1.7);
	cairo_stroke(c);
}

/*!
 * A progress bar @p w wide at (@p x, @p y): filled to @p fraction, or, with @p fraction below 0
 * (what cannot be measured), a segment moving along it.
 */
inline void
bar(cairo_t *c, double x, double y, double w, double fraction, double now, double h = 10)
{
	fill_box(c, x, y, w, h, h / 2, kTrack);
	cairo_save(c);
	pico4_overlay::rounded(c, x, y, w, h, h / 2);
	cairo_clip(c);
	set(c, kBlue);
	if (fraction < 0) {
		const double seg = w * 0.3, at = std::fmod(now / 1.4, 1.0) * (w + seg) - seg;
		pico4_overlay::rounded(c, x + at, y, seg, h, h / 2);
		cairo_fill(c);
	} else if (fraction > 0) {
		pico4_overlay::rounded(c, x, y, std::max(h, w * std::min(fraction, 1.0)), h, h / 2);
		cairo_fill(c);
	}
	cairo_restore(c);
}

//! A list's scroll track at the group's right edge: where the @p visible rows from @p first are, of @p count.
inline void
scroll_track(cairo_t *c, double x, double y, double h, int first, int visible, int count)
{
	if (count <= visible) {
		return;
	}
	fill_box(c, x, y, 6, h, 3, kSurface);
	const double thumb = std::max(40.0, h * visible / count), pos = (h - thumb) * first / (count - visible);
	fill_box(c, x, y + pos, 6, thumb, 3, kScrollThumb);
}

//! A box to tick, @p size px, at (@p x, @p y), in @p ink.
inline void
tick_box(cairo_t *c, double x, double y, double size, bool checked, Rgb ink)
{
	pico4_overlay::rounded(c, x + 1, y + 1, size - 2, size - 2, 8);
	set(c, ink);
	cairo_set_line_width(c, 2.5);
	cairo_stroke(c);
	if (checked) {
		icon(c, kCheck, x + 4, y + 4, size - 8, ink);
	}
}

//! The headset's picture (the client's art), @p size px square with rounded corners; a chip where there is none.
inline void
headset_art(cairo_t *c, double x, double y, double size)
{
	static RsvgHandle *art = nullptr;
	static bool tried = false;
	if (!tried) {
		tried = true;
		const char *path = getenv("PICO4_HEADSET_ART");
		art = rsvg_handle_new_from_file(path != nullptr ? path : "/usr/share/pico4/headset.svg", nullptr);
	}
	cairo_save(c);
	pico4_overlay::rounded(c, x, y, size, size, size * 0.23);
	cairo_clip(c);
	pico4_text::unmirror(c, x, size); // the headset as it is
	if (art != nullptr) {
		RsvgRectangle box = {x, y, size, size};
		rsvg_handle_render_document(art, c, &box, nullptr);
	} else {
		set(c, kSurface);
		cairo_paint(c);
		icon(c, kLenses, x + size * 0.27, y + size * 0.27, size * 0.46, kBlue);
	}
	cairo_restore(c);
}

} // namespace pico4_ui
