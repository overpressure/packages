// Copyright 2026, overpressure contributors.
// SPDX-License-Identifier: BSL-1.0
/*
 * Text for the SteamVR panels in any of Steam's languages: Pango lays it out (line breaks, Arabic,
 * Thai, right to left) and fontconfig finds the glyphs. The image's own fonts cover Latin, Greek
 * and Cyrillic; the Steam client brings Noto for every script it shows (its clientui/fonts),
 * which is added to fontconfig's fonts for this process.
 */
#pragma once

#include <cairo/cairo.h>
#include <fontconfig/fontconfig.h>
#include <pango/pangocairo.h>
#include <unistd.h>

#include <algorithm>
#include <cstdio>
#include <string>
#include <vector>

namespace pico4_text {

enum Align
{
	kStart,  //!< left, or right in a right-to-left language
	kCenter,
};

//! The fonts in order: the image's, then the Steam client's for every other script.
constexpr const char *kFamilies = "Adwaita Sans, Go Noto Kurrent-Regular, Go Noto Kurrent, Noto Sans, sans-serif";

/*!
 * Add the Steam client's fonts below @p steam (its install folder) to this process's fonts, once;
 * false while it has none (the client unpacks itself at its first start).
 */
inline bool
add_steam_fonts(const std::string &steam)
{
	static bool added = false;
	if (added) {
		return true;
	}
	const std::string dir = steam + "/clientui/fonts";
	if (access(dir.c_str(), R_OK) != 0) {
		return false;
	}
	FcConfig *config = FcConfigGetCurrent();
	added = FcConfigAppFontAddDir(config, reinterpret_cast<const FcChar8 *>(dir.c_str())) == FcTrue;
	if (added) {
		// Pango's font map caches the fonts it has seen: start again with the new ones.
		pango_cairo_font_map_set_default(nullptr);
	}
	return added;
}

/*!
 * Whether @p c draws a mirrored page, a right-to-left language's: its x axis turned around, so that
 * the pages lay out once, left to right, and read from the right in Arabic.
 */
inline bool
mirrored(cairo_t *c)
{
	cairo_matrix_t m;
	cairo_get_matrix(c, &m);
	return m.xx < 0;
}

/*!
 * On a mirrored page, turn the x axis back around inside the box from @p x, @p width wide: what is
 * read or shows a real thing (a text, a picture) keeps its own orientation in the mirrored place.
 */
inline void
unmirror(cairo_t *c, double x, double width)
{
	if (mirrored(c)) {
		cairo_translate(c, 2 * x + width, 0);
		cairo_scale(c, -1, 1);
	}
}

/*!
 * Lay @p layout (its text set) out from its start: on a mirrored page every line starts on the right, each
 * paragraph in its own direction ("7.2.0-phoenix" keeps its order); elsewhere each paragraph in its own
 * direction (@p natural, a right-to-left one from the right) or all from the left.
 */
inline void
start_side(PangoLayout *layout, bool rtl_page, bool natural, Align align)
{
	pango_layout_set_auto_dir(layout, rtl_page || natural ? TRUE : FALSE);
	if (align == kCenter) {
		pango_layout_set_alignment(layout, PANGO_ALIGN_CENTER);
	} else if (rtl_page) {
		// Pango swaps left and right for a paragraph running against the layout's (left to right) base.
		const bool rtl_text = pango_layout_get_direction(layout, 0) == PANGO_DIRECTION_RTL;
		pango_layout_set_alignment(layout, rtl_text ? PANGO_ALIGN_LEFT : PANGO_ALIGN_RIGHT);
	} else {
		pango_layout_set_alignment(layout, PANGO_ALIGN_LEFT);
	}
}

/*!
 * Where the texts drawn while recording lie, in the surface's pixels: the renders check that no two
 * overlap, as a long translation would make them.
 */
struct Inked
{
	double x0, y0, x1, y1;
	std::string text;
};

inline bool &
recording()
{
	static bool on = false;
	return on;
}

inline std::vector<Inked> &
inked()
{
	static std::vector<Inked> boxes;
	return boxes;
}

//! The texts drawn while recording that did not fit and end in an ellipsis.
inline std::vector<std::string> &
cut()
{
	static std::vector<std::string> texts;
	return texts;
}

//! The texts drawn while recording with letters no font here has: not measurable, so not checked.
inline int &
unmeasured()
{
	static int n = 0;
	return n;
}

//! Note where @p layout's ink lies, drawn at (@p x, @p y), inside the clip.
inline void
note(cairo_t *c, PangoLayout *layout, double x, double y, const std::string &text)
{
	if (!recording()) {
		return;
	}
	// Without a font for its letters (the build has fewer fonts than the headset) the layout measures
	// placeholder boxes: neither its place nor its cut says anything.
	if (pango_layout_get_unknown_glyphs_count(layout) > 0) {
		unmeasured()++;
		return;
	}
	if (pango_layout_is_ellipsized(layout)) {
		cut().push_back(text);
	}
	PangoRectangle ink;
	pango_layout_get_pixel_extents(layout, &ink, nullptr);
	if (ink.width <= 0 || ink.height <= 0) {
		return;
	}
	double cx0, cy0, cx1, cy1;
	cairo_clip_extents(c, &cx0, &cy0, &cx1, &cy1);
	double x0 = std::max(x + ink.x, cx0), y0 = std::max(y + ink.y, cy0);
	double x1 = std::min(x + ink.x + ink.width, cx1), y1 = std::min(y + ink.y + ink.height, cy1);
	if (x1 <= x0 || y1 <= y0) {
		return; // all of it outside the clip: not shown
	}
	cairo_user_to_device(c, &x0, &y0);
	cairo_user_to_device(c, &x1, &y1);
	inked().push_back({std::min(x0, x1), std::min(y0, y1), std::max(x0, x1), std::max(y0, y1), text});
}

/*!
 * Print the texts recorded since the last call that overlap one another by more than a pixel, or are
 * cut short, on @p page; returns how many, and starts the next record.
 */
inline int
overlaps(const char *page)
{
	int n = 0;
	const std::vector<Inked> &b = inked();
	for (size_t i = 0; i < b.size(); i++) {
		for (size_t j = i + 1; j < b.size(); j++) {
			const double w = std::min(b[i].x1, b[j].x1) - std::max(b[i].x0, b[j].x0);
			const double h = std::min(b[i].y1, b[j].y1) - std::max(b[i].y0, b[j].y0);
			if (w > 1 && h > 1) {
				fprintf(stderr, "%s: \"%s\" overlaps \"%s\"\n", page, b[i].text.c_str(), b[j].text.c_str());
				n++;
			}
		}
	}
	inked().clear();
	// A text cut short (an ellipsis) counts too: a translation that does not fit its place.
	n += (int)cut().size();
	for (const std::string &text : cut()) {
		fprintf(stderr, "%s: \"%s\" cut short\n", page, text.c_str());
	}
	cut().clear();
	if (unmeasured() > 0) {
		fprintf(stderr, "%s: %d texts not checked, no font for their letters here\n", page, unmeasured());
		unmeasured() = 0;
	}
	return n;
}

/*!
 * @p text at @p size px, wrapped to @p width, its first line's top at @p y; returns the height.
 * @p measure only measures.
 */
inline double
draw(cairo_t *c, const std::string &text, double x, double y, double width, double size, bool bold,
     Align align = kStart, bool measure = false)
{
	const bool rtl_page = mirrored(c);
	cairo_save(c);
	unmirror(c, x, width);
	PangoLayout *layout = pango_cairo_create_layout(c);
	PangoFontDescription *font = pango_font_description_from_string(kFamilies);
	pango_font_description_set_absolute_size(font, size * PANGO_SCALE);
	pango_font_description_set_weight(font, bold ? PANGO_WEIGHT_BOLD : PANGO_WEIGHT_NORMAL);
	pango_layout_set_font_description(layout, font);
	pango_layout_set_width(layout, (int)(width * PANGO_SCALE));
	pango_layout_set_wrap(layout, PANGO_WRAP_WORD_CHAR);
	pango_layout_set_text(layout, text.c_str(), -1);
	start_side(layout, rtl_page, true, align);
	int w, h;
	pango_layout_get_pixel_size(layout, &w, &h);
	if (!measure) {
		cairo_move_to(c, x, y);
		pango_cairo_show_layout(c, layout);
		note(c, layout, x, y, text);
	}
	pango_font_description_free(font);
	g_object_unref(layout);
	cairo_restore(c);
	return h;
}

/*!
 * One line of @p text, cut with an ellipsis to @p width; with @p natural a right-to-left text starts on
 * the right, else on the left (rows of mixed scripts); on a mirrored page every line starts on the right.
 */
inline void
line(cairo_t *c, const std::string &text, double x, double y, double width, double size, bool bold, bool natural = true)
{
	const bool rtl_page = mirrored(c);
	cairo_save(c);
	unmirror(c, x, width);
	PangoLayout *layout = pango_cairo_create_layout(c);
	PangoFontDescription *font = pango_font_description_from_string(kFamilies);
	pango_font_description_set_absolute_size(font, size * PANGO_SCALE);
	pango_font_description_set_weight(font, bold ? PANGO_WEIGHT_BOLD : PANGO_WEIGHT_NORMAL);
	pango_layout_set_font_description(layout, font);
	pango_layout_set_width(layout, (int)(width * PANGO_SCALE));
	pango_layout_set_ellipsize(layout, PANGO_ELLIPSIZE_END);
	pango_layout_set_single_paragraph_mode(layout, TRUE);
	pango_layout_set_text(layout, text.c_str(), -1);
	start_side(layout, rtl_page, natural, kStart);
	cairo_move_to(c, x, y);
	pango_cairo_show_layout(c, layout);
	note(c, layout, x, y, text);
	pango_font_description_free(font);
	g_object_unref(layout);
	cairo_restore(c);
}

/*!
 * An input field's one line of @p text from the left, its end in view: what is wider than @p width
 * leaves on the left, as a field scrolls while one types. Returns the width drawn, for the caret. A
 * mirrored page unmirrors the field with its caret (a network's name and password read left to right).
 */
inline double
field(cairo_t *c, const std::string &text, double x, double y, double width, double size)
{
	PangoLayout *layout = pango_cairo_create_layout(c);
	PangoFontDescription *font = pango_font_description_from_string(kFamilies);
	pango_font_description_set_absolute_size(font, size * PANGO_SCALE);
	pango_layout_set_font_description(layout, font);
	pango_layout_set_single_paragraph_mode(layout, TRUE);
	pango_layout_set_auto_dir(layout, FALSE);
	pango_layout_set_text(layout, text.c_str(), -1);
	int w = 0, h = 0;
	pango_layout_get_pixel_size(layout, &w, &h);
	const double shift = w > width ? w - width : 0;
	cairo_save(c);
	cairo_rectangle(c, x, y - size, width, h + 2 * size);
	cairo_clip(c);
	cairo_move_to(c, x - shift, y);
	pango_cairo_show_layout(c, layout);
	note(c, layout, x - shift, y, text);
	cairo_restore(c);
	pango_font_description_free(font);
	g_object_unref(layout);
	return w > width ? width : w;
}

} // namespace pico4_text
