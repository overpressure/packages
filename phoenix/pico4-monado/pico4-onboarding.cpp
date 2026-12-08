// Copyright 2026, overpressure contributors.
// SPDX-License-Identifier: BSL-1.0
/*
 * pico4-onboarding: the first-run setup in the headset (docs/session.md#first-run-setup).
 *
 * Steam runs its own setup only on Valve's factory image; on an installed system with no saved
 * account it goes to the sign-in. This is the PICO 4's, before the first sign-in, once, in the
 * overpressure client's look (pico4_ui.hpp) and in the order it can be done:
 *
 * 1. The controllers, hands-free: no laser can point before one is paired, so the station listens
 *    as soon as the setup shows, for one controller after the other, through the driver's pairing
 *    socket (pico4_station.h), while the page shows which two buttons to hold (pico4_pair_ui.hpp).
 *    With one there, its laser may go on with one; with both, the lenses follow by themselves. Both
 *    paired already: the setup starts at the lenses.
 * 2. The lens distance, by the thumbstick (left and right): text may hurt to read before, so a
 *    pattern that is sharp at the right distance, the distance large, and buttons too large to miss.
 * 3. Steam's language (the client restarts in it) and time zone (the system's), Wi-Fi, done; their
 *    lists scroll with the thumbstick.
 *
 * In the chosen language: the client's own words where it has them, ours otherwise (pico4_setup.h,
 * pico4-onboarding.strings). Finishing it leaves ~/.local/share/pico4/setup-done; after that it
 * exits at once, and overpressure-settings has the lenses and the controllers.
 *
 *   pico4-onboarding [--render DIR [LANGUAGE]]
 *
 * --render draws every page into DIR as PNG files, without SteamVR, in LANGUAGE (Steam's name), and
 * fails when two of a page's texts overlap.
 */
#include "pico4_lens_panel.h"
#include "pico4_onboarding.h"
#include "pico4_pair_ui.hpp"
#include "pico4_pairing.h"
#include "pico4_panels.hpp"
#include "pico4_ui.hpp"

#include <fcntl.h>
#include <sys/wait.h>

#include <algorithm>
#include <cstdlib>

namespace {

using namespace pico4_overlay;
using namespace pico4_panels;
using namespace pico4_ui;

volatile sig_atomic_t g_stop;

void
stop_requested(int)
{
	g_stop = 1;
}

void
set_mark(const char *name)
{
	mkdir(home_path("/.local").c_str(), 0755);
	mkdir(home_path("/.local/share").c_str(), 0755);
	mkdir(home_path("/.local/share/pico4").c_str(), 0755);
	std::ofstream(home_path((std::string("/.local/share/pico4/") + name).c_str())) << "1\n";
}

//! The system's time zone: /etc/localtime's target below zoneinfo, "" when it has none.
std::string
system_zone()
{
	char target[256];
	const ssize_t n = readlink("/etc/localtime", target, sizeof(target) - 1);
	if (n <= 0) {
		return "";
	}
	target[n] = '\0';
	const char *z = strstr(target, "zoneinfo/");
	return z != nullptr ? z + 9 : "";
}

//! A child process with its output collected and its input written at the start, without waiting.
struct Job
{
	pid_t pid = -1;
	int out = -1;
	std::string output;
	int status = -1;

	bool running() const { return pid > 0; }

	//! Start @p argv with @p input on its standard input (a secret goes only there).
	bool start(const std::vector<std::string> &argv, const std::string &input = std::string())
	{
		if (running()) {
			return false;
		}
		int in_pipe[2], out_pipe[2];
		if (pipe2(in_pipe, O_CLOEXEC) != 0) {
			return false;
		}
		if (pipe2(out_pipe, O_CLOEXEC) != 0) {
			close(in_pipe[0]);
			close(in_pipe[1]);
			return false;
		}
		std::vector<char *> args;
		for (const std::string &a : argv) {
			args.push_back(const_cast<char *>(a.c_str()));
		}
		args.push_back(nullptr);
		pid = fork();
		if (pid == 0) {
			dup2(in_pipe[0], 0);
			dup2(out_pipe[1], 1);
			dup2(out_pipe[1], 2);
			execvp(args[0], args.data());
			_exit(127);
		}
		close(in_pipe[0]);
		close(out_pipe[1]);
		if (pid < 0) {
			close(in_pipe[1]);
			close(out_pipe[0]);
			return false;
		}
		if (!input.empty() && write(in_pipe[1], input.data(), input.size()) != (ssize_t)input.size()) {
			fprintf(stderr, "pico4-onboarding: %s: its input not written\n", argv[0].c_str());
		}
		close(in_pipe[1]);
		out = out_pipe[0];
		fcntl(out, F_SETFL, fcntl(out, F_GETFL) | O_NONBLOCK);
		output.clear();
		status = -1;
		return true;
	}

	//! Take its output; true when it ended in this call (status then holds its exit status).
	bool poll()
	{
		if (!running()) {
			return false;
		}
		char buf[1024];
		ssize_t n;
		while ((n = read(out, buf, sizeof(buf))) > 0) {
			output.append(buf, (size_t)n);
		}
		int st;
		if (waitpid(pid, &st, WNOHANG) != pid) {
			return false;
		}
		while ((n = read(out, buf, sizeof(buf))) > 0) {
			output.append(buf, (size_t)n);
		}
		close(out);
		out = -1;
		pid = -1;
		status = WIFEXITED(st) ? WEXITSTATUS(st) : 128;
		return true;
	}
};

struct Setup
{
	bool active = false; //!< the setup's pages are up (once the driver said where the controllers are)
	enum pico4_setup_page page = PICO4_SETUP_CONTROLLERS;
	int first = 0; //!< the list's first row shown (the thumbstick scrolls it)
	int language = 0;
	int zone = 0;
	std::vector<pico4_setup_network> nets;
	bool scanned = false, wifi_on = true;
	std::string wifi_message; //!< the list's note: the network just joined
	enum pico4_setup_wifi_step wifi = PICO4_WIFI_LIST;
	std::string ssid;      //!< the network being joined
	bool hidden = false;   //!< that network hides its name
	bool secured = false;  //!< that network asks for a password
	char entry[PICO4_SETUP_TEXT] = {}; //!< the name or password being typed
	bool reveal = false;   //!< the password shown as typed
	bool retry = false;    //!< the password again, after a refused one
	enum pico4_setup_join join = PICO4_JOIN_OK;
	double step_at = 0;    //!< when the Wi-Fi step began (the spinner, the joined sign's time)
	bool keyboard = false; //!< SteamVR's keyboard is up for the field
	int typed = 0;         //!< characters the keyboard sent since it came up
	int ipd = -1, ipd_target = -1;
	bool ipd_warning = false;   //!< the warning below 62 mm shows (pico4_setup_ipd_gate)
	bool ipd_confirmed = false; //!< its box is ticked, until the page is entered again
	bool ipd_drag = false;      //!< the slider is held
	double slider_x0 = 0, slider_x1 = 1; //!< the slider's ends, as last drawn
	std::string message;   //!< a page's note (the language's restart, a failure)
	bool message_error = false;
	double next_scan = 0;
	Job language_job, zone_job, scan_job, connect_job, ipd_job, radio_job, forget_job;
};

struct State
{
	bool shown = false;     //!< The panel in front of the wearer.
	bool known = false;     //!< The driver answered a status.
	bool left = false, right = false;
	bool left_paired = false, right_paired = false; //!< connected, or paired but away
	int pairing = 0;        //!< The hand being paired: 1 left, 2 right.
	double pairing_at = 0;  //!< when the station began to listen
	int last_hands_free = 0;
	double both_at = 0;     //!< when both controllers were first there on the pairing page
	std::string message;
	struct pico4_hits hits; //!< the panel's controls, as last drawn
	int hover = PICO4_HIT_NONE, pressed = PICO4_HIT_NONE;
	Setup setup;
};

// -- Drawing --------------------------------------------------------------------------------------

//! The controls, as their boxes register while a page draws (pico4_ui_hits.h).
enum Id
{
	kBack = 1,
	kNext,
	kMiddle,  //!< Refresh, or Turn on Wi-Fi
	kOne,     //!< go on with one controller
	kField,
	kShowPassword,
	kLensMinus,
	kLensPlus,
	kLensSlider,
	kLensWarning,
	kRow0 = 100, //!< a list's row by its index
};

constexpr double kSide = pico4_ui::kSide;
//! A list's window: four rows between the top bar and the footer.
constexpr int kListRows = 6;
constexpr double kListY = pico4_ui::kTopbarH + 24, kListH = kListRows * pico4_ui::kRowH;
//! Seconds the pairing page shows both controllers before the lenses come.
constexpr double kBothShown = 1.6;

//! The list's count of rows on the page.
int
list_count(const Setup &u)
{
	switch (u.page) {
	case PICO4_SETUP_LANGUAGE: return PICO4_SETUP_LANGUAGES;
	case PICO4_SETUP_TIMEZONE: return PICO4_SETUP_ZONES;
	case PICO4_SETUP_WIFI: // and the hidden network; past the list, none
		return u.wifi_on && u.wifi == PICO4_WIFI_LIST ? (int)u.nets.size() + 1 : 0;
	default: return 0;
	}
}

//! Whether the input page's text can be sent: a name for a hidden network, a usable password.
bool
entry_ok(const Setup &u)
{
	return u.wifi == PICO4_WIFI_NAME ? u.entry[0] != '\0' : pico4_setup_password_ok(u.entry, u.hidden && !u.secured);
}

//! The page's top bar: its title, its step as the line under it, and how its thumbstick works.
void
page_top(cairo_t *c, const Frame &f, const Texts &t, const Setup &u, const std::string &title, const std::string &crumb = "",
         int back_id = PICO4_HIT_NONE)
{
	const double progress = (u.page + 1.0) / PICO4_SETUP_PAGES;
	const bool list = list_count(u) > kListRows;
	const std::string hint = u.page == PICO4_SETUP_IPD ? t.our("thumb_lr") : list ? t.our("thumb_scroll") : "";
	char step[16], pages[16];
	snprintf(step, sizeof(step), "%d", u.page + 1);
	snprintf(pages, sizeof(pages), "%d", PICO4_SETUP_PAGES);
	topbar(c, f, title, crumb, back_id, hint.empty() ? kIcons : u.page == PICO4_SETUP_IPD ? kStick : kStickV,
	       hint.empty() ? fill(fill(t.our("step_of"), step), pages) : hint, progress);
}

//! A list row's frame: chosen, hovered, the line above it; its box registered.
void
list_row(cairo_t *c, const Frame &f, int index, double y, bool chosen, bool first_shown)
{
	const int id = kRow0 + index;
	const double x = kSide, w = PICO4_TOUR_W - 2 * kSide;
	if (chosen) {
		set(c, kSelected);
		cairo_rectangle(c, x, y, w, kRowH);
		cairo_fill(c);
	} else if (f.hover == id || f.pressed == id) {
		set(c, kHover);
		cairo_rectangle(c, x, y, w, kRowH);
		cairo_fill(c);
	}
	if (!first_shown) {
		row_line(c, x + 32, y, w - 64);
	}
	pico4_hits_add(f.hits, id, x, y, w, kRowH);
}

//! Signal bars (0-4) whose right end is @p right, centred on @p mid.
double
signal_bars(cairo_t *c, double right, double mid, int bars)
{
	const double w = 4 * 7 - 2, x = right - w;
	for (int b = 0; b < 4; b++) {
		const double h = 6 + b * 5;
		pico4_overlay::rounded(c, x + b * 7, mid + 11 - h, 5, h, 1.5);
		set(c, kMuted, b < bars ? 1 : 0.35);
		cairo_fill(c);
	}
	return w;
}

//! The list pages: languages, time zones, networks, in a group the thumbstick scrolls.
void
draw_list(cairo_t *c, const Frame &f, const State &s, const Texts &t)
{
	const Setup &u = s.setup;
	const int count = list_count(u);
	const double x = kSide, w = PICO4_TOUR_W - 2 * kSide;
	group(c, x, kListY, w, kListH);
	cairo_save(c);
	pico4_overlay::rounded(c, x, kListY, w, kListH, kGroupR);
	cairo_clip(c);
	pico4_hits_clip(f.hits, kListY, kListY + kListH);
	for (int r = 0; r < kListRows && u.first + r < count; r++) {
		const int i = u.first + r;
		const double y = kListY + r * kRowH, mid = y + kRowH / 2, text_x = x + 32;
		double right = x + w - 40;
		if (u.page == PICO4_SETUP_LANGUAGE) {
			const pico4_setup_language &l = pico4_setup_languages[i];
			const std::string own = t.language_text(l.steam, "Language_Name", l.english);
			list_row(c, f, i, y, i == u.language, r == 0);
			if (i == u.language) {
				icon(c, kCheck, right - 28, mid - 14, 28, kBlue);
				right -= 44;
			}
			if (own != l.english) {
				const double ew = std::min(text_width(c, l.english, kSmall, false), 300.0);
				line_mid(c, l.english, right - ew, mid, ew + 2, kSmall, false, kMuted);
				right -= ew + 20;
			}
			line_mid(c, own, text_x, mid, right - text_x, kBody, true, kText);
		} else if (u.page == PICO4_SETUP_TIMEZONE) {
			const pico4_setup_zone &z = pico4_setup_zones[i];
			char offset[16];
			pico4_setup_offset_text(z.offset, offset, sizeof(offset));
			const std::string region = t.steam_text((std::string("TimeZoneRegion_") + z.region).c_str(), z.zone);
			const std::string cities = t.steam_text((std::string("TimeZoneCities_") + z.cities).c_str(), "");
			list_row(c, f, i, y, i == u.zone, r == 0);
			if (i == u.zone) {
				icon(c, kCheck, right - 28, mid - 14, 28, kBlue);
				right -= 44;
			}
			const double ow = text_width(c, offset, kSmall, false);
			line_mid(c, offset, right - ow, mid, ow + 2, kSmall, false, kMuted);
			right -= ow + 24;
			line_mid(c, region, text_x, cities.empty() ? mid : mid - 14, right - text_x, kBody, true, kText);
			if (!cities.empty()) {
				line_mid(c, cities, text_x, mid + 18, right - text_x, kSmall - 2, false, kMuted);
			}
		} else if (i == (int)u.nets.size()) {
			list_row(c, f, i, y, false, r == 0);
			line_mid(c, t.steam_text("Settings_Internet_Hidden_Network", "Hidden Network"), text_x, mid, right - text_x, kBody,
			         false, kMuted);
		} else {
			const pico4_setup_network &n = u.nets[(size_t)i];
			list_row(c, f, i, y, n.active, r == 0);
			if (n.secured) {
				icon(c, kLock, right - 24, mid - 12, 24, kMuted);
				right -= 40;
			}
			right -= signal_bars(c, right, mid, pico4_setup_bars(n.signal)) + 20;
			if (n.active) {
				right -= pill(c, t.steam_text("Login_Welcome_Connected", "Connected"), right, mid, kGood, true) + 20;
			}
			line_mid(c, n.ssid, text_x, mid, right - text_x, kBody, true, kText);
		}
	}
	pico4_hits_clip(f.hits, -1e9, 1e9);
	cairo_restore(c);
	scroll_track(c, x + w - 16, kListY + 10, kListH - 20, u.first, kListRows, count);
}

//! The footer's buttons: Back on the left, the page's main button on the right, a middle one when given.
void
footer_buttons(cairo_t *c, const Frame &f, const Texts &t, const std::string &next, Icon next_icon, bool next_ok,
               const std::string &middle = "", Icon middle_icon = kIcons, bool back = true)
{
	footer(c, f);
	const double y = footer_y(f);
	double x = kSide;
	if (back) {
		x += button(c, f, kBack, x, y, 0, t.steam_text("Button_Back", "Back"), kSecondary, kLeft) + 16;
	}
	if (!middle.empty()) {
		button(c, f, kMiddle, x, y, 0, middle, kGhost, middle_icon);
	}
	const double nw = text_width(c, next, kButtonText, true) + 28 + 12 + 64;
	button(c, f, kNext, f.w - kSide - std::max(nw, 220.0), y, std::max(nw, 220.0), next, kPrimaryKind, kIcons, next_icon, next_ok);
}

//! A note in the content's room under the list (or the page's words): a failure in red.
void
note(cairo_t *c, const std::string &text, bool error, double y)
{
	if (text.empty()) {
		return;
	}
	set(c, error ? kBadText : kMuted);
	pico4_text::line(c, text, kSide + 8, y, PICO4_TOUR_W - 2 * kSide - 16, kSmall, false);
}

//! The first page: pairing, hands-free; with one controller there, its laser may go on with one.
void
draw_controllers(cairo_t *c, const Frame &f, const State &s, const Texts &t)
{
	const Setup &u = s.setup;
	pico4_pair_ui::Pairing p;
	p.known = s.known;
	p.left = s.left;
	p.right = s.right;
	p.pairing = s.pairing;
	p.listen_left = std::max(0.0, PICO4_PAIRING_LISTEN_S - (f.now - s.pairing_at));
	p.message = s.message;
	const double pills = pico4_pair_ui::hand_pills(c, f, t, p);
	topbar(c, f, t.our("controllers_title"), "", PICO4_HIT_NONE, kIcons, "", (u.page + 1.0) / PICO4_SETUP_PAGES,
	       pills + 24);
	const bool one = (s.left || s.right) && !(s.left && s.right);
	pico4_pair_ui::content(c, f, t, p, one, true);
	if (one) {
		footer(c, f);
		const double y = footer_y(f), mid = y + kButtonH / 2;
		const std::string label = t.our("continue_one");
		const double bw = text_width(c, label, kButtonText, true) + 28 + 12 + 64;
		icon(c, kController, kSide, mid - 14, 28, kMuted);
		// The line takes the footer up to the button.
		line_mid(c, t.our(s.left ? "pair_can_point_left" : "pair_can_point_right"), kSide + 40, mid,
		         f.w - kSide - bw - 24 - (kSide + 40), kSmall, false, kMuted);
		button(c, f, kNext, f.w - kSide - bw, y, bw, label, kGhost, kIcons, kRight);
	}
}

//! The lens distance: a pattern that is sharp at the right distance, the distance large, −, the slider, +.
void
draw_ipd(cairo_t *c, const Frame &f, State &s, const Texts &t)
{
	Setup &u = s.setup;
	page_top(c, f, t, u, t.our("setup_ipd_title"));
	// A Siemens star: its black and white wedges blur together while the lenses are not set. It and the
	// column beside it stand in the middle of the room above the footer.
	const double room = f.h - kFooterH - kTopbarH, ss = 380, column = 116 + 140 + 16 + kButtonH;
	const double sx = kSide, sy = kTopbarH + (room - ss) / 2, cx = sx + ss / 2, cy = sy + ss / 2;
	cairo_save(c);
	pico4_overlay::rounded(c, sx, sy, ss, ss, 24);
	cairo_clip(c);
	cairo_set_source_rgb(c, 1, 1, 1);
	cairo_paint(c);
	cairo_set_source_rgb(c, 0, 0, 0);
	for (int i = 0; i < 36; i++) {
		const double a = 2 * M_PI * i / 36, b = 2 * M_PI * (i + 0.5) / 36;
		cairo_move_to(c, cx, cy);
		cairo_arc(c, cx, cy, ss * 0.75, a, b);
		cairo_close_path(c);
	}
	cairo_fill(c);
	cairo_restore(c);
	// The distance, the room for the warning, the controls.
	const double x = sx + ss + 48, w = PICO4_TOUR_W - kSide - x;
	const int shown = u.ipd_target >= 0 ? u.ipd_target : u.ipd;
	char mm[32];
	if (shown >= 0) {
		snprintf(mm, sizeof(mm), "%d.%d", shown / 100, shown % 100 / 10);
	} else {
		snprintf(mm, sizeof(mm), "\xE2\x80\xA6");
	}
	set(c, shown >= 0 && shown < PICO4_SETUP_IPD_CLOSE ? kOrange : kText);
	const double top = sy + (ss - column) / 2;
	pico4_text::line(c, mm, x, top - 6, 320, 96, true);
	set(c, kMuted);
	pico4_text::line(c, "mm", x + text_width(c, mm, 96, true) + 12, top + 46, 80, 36, false);
	const double slot_y = top + 116, slot_h = 140;
	if (u.ipd_warning) {
		const bool hover = f.hover == kLensWarning || f.pressed == kLensWarning;
		fill_box(c, x, slot_y, w, slot_h, 16, kWarnBg);
		pico4_overlay::rounded(c, x + 0.5, slot_y + 0.5, w - 1, slot_h - 1, 16);
		set(c, hover ? kWarnHeading : kWarnLine);
		cairo_set_line_width(c, hover ? 2 : 1);
		cairo_stroke(c);
		set(c, kWarnText);
		// The tick under the words, however many lines they take (the room fits two).
		const double said = pico4_text::draw(c, t.our("lens_close_short"), x + 20, slot_y + 16, w - 40, kSmall, false);
		const double tick_y = std::min(slot_y + 16 + said + 14, slot_y + slot_h - 48);
		tick_box(c, x + 20, tick_y, 34, u.ipd_confirmed, kWarnHeading);
		line_mid(c, t.our("lens_closer"), x + 68, tick_y + 17, w - 90, kSmall, true, kWarnHeading);
		pico4_hits_add(f.hits, kLensWarning, x, slot_y, w, slot_h);
	} else {
		set(c, kMuted);
		pico4_text::draw(c, t.our("setup_ipd_text"), x, slot_y + 20, w, kBody, false);
	}
	const double ry = slot_y + slot_h + 16;
	button(c, f, kLensMinus, x, ry, kButtonH, "", kSecondary, kMinus);
	button(c, f, kLensPlus, x + w - kButtonH, ry, kButtonH, "", kSecondary, kPlus);
	u.slider_x0 = x + kButtonH + 32;
	u.slider_x1 = x + w - kButtonH - 32;
	const double mid = ry + kButtonH / 2, sw = u.slider_x1 - u.slider_x0;
	fill_box(c, u.slider_x0, mid - 4, sw, 8, 4, kTrack);
	fill_box(c, u.slider_x0, mid + 10, pico4_panel_slider_x(PICO4_PANEL_MM_CLOSE, u.slider_x0, u.slider_x1) - u.slider_x0, 4, 2,
	         kOrange);
	if (shown >= 0) {
		const double knob = pico4_panel_slider_x(shown / 100.0, u.slider_x0, u.slider_x1);
		fill_box(c, u.slider_x0, mid - 4, knob - u.slider_x0, 8, 4, kBlue);
		cairo_arc(c, knob, mid, f.hover == kLensSlider || u.ipd_drag ? 23 : 20, 0, 2 * M_PI);
		set(c, kWhite);
		cairo_fill(c);
	}
	pico4_hits_add(f.hits, kLensSlider, u.slider_x0 - 20, ry, sw + 40, kButtonH);
	footer(c, f);
	const std::string label = t.our("looks_sharp");
	const double bw = text_width(c, label, kButtonText, true) + 28 + 12 + 64;
	button(c, f, kNext, f.w - kSide - bw, footer_y(f), bw, label, kPrimaryKind, kCheck);
}

/*!
 * The Wi-Fi page past its list: the hidden network's name or the password in a field, typed on
 * SteamVR's keyboard; the attempt, with its sign and Steam's words for its end.
 */
void
draw_wifi_step(cairo_t *c, const Frame &f, const State &s, const Texts &t)
{
	const Setup &u = s.setup;
	const std::string wifi = t.steam_text("Settings_Internet_WiFi", "Wi-Fi");
	if (u.wifi == PICO4_WIFI_NAME || u.wifi == PICO4_WIFI_PASSWORD) {
		const bool name = u.wifi == PICO4_WIFI_NAME;
		page_top(c, f, t, u, name ? t.steam_text("Settings_Internet_Hidden_Network", "Hidden Network") : u.ssid, wifi, kBack);
		const double x = kSide + 80, w = PICO4_TOUR_W - 2 * x, fy = kTopbarH + 96, fh = 76;
		group_label(c,
		            name ? t.steam_text("Settings_Internet_Enter_NetworkName", "Network Name")
		                 : t.steam_text("Settings_Internet_Enter_Password", "Password"),
		            x, fy - 36, w);
		const bool focus = u.keyboard || f.hover == kField || f.pressed == kField;
		fill_box(c, x, fy, w, fh, 14, kInset);
		pico4_overlay::rounded(c, x + 0.5, fy + 0.5, w - 1, fh - 1, 14);
		set(c, focus ? kBlue : kLine);
		cairo_set_line_width(c, focus ? 2 : 1);
		cairo_stroke(c);
		if (focus) {
			hover_ring(c, x, fy, w, fh, 14);
		}
		pico4_hits_add(f.hits, kField, x, fy, w, fh);
		std::string shown = u.entry;
		if (!name && !u.reveal) {
			shown.clear();
			for (size_t i = pico4_setup_text_chars(u.entry); i > 0; i--) {
				shown += "\xE2\x97\x8F"; // a dot for each character
			}
		}
		const double tx = x + 24, tw = w - 48 - (name ? 0 : 56);
		set(c, kText);
		cairo_save(c);
		pico4_text::unmirror(c, tx, tw); // the name or password reads left to right, as typed
		const double drawn = shown.empty() ? 0 : pico4_text::field(c, shown, tx, fy + 20, tw, 28);
		if (u.keyboard && std::fmod(f.now, 1.0) < 0.6) {
			// The caret, blinking while the keyboard is up.
			cairo_rectangle(c, tx + drawn + 3, fy + 18, 3, fh - 36);
			cairo_fill(c);
		}
		cairo_restore(c);
		if (!name) {
			// Show the password: the eye in the field.
			const bool hover = f.hover == kShowPassword || f.pressed == kShowPassword;
			icon(c, kEye, x + w - 56, fy + (fh - 30) / 2, 30, u.reveal || hover ? kText : kMuted);
			pico4_hits_add(f.hits, kShowPassword, x + w - 72, fy, 72, fh);
		}
		set(c, u.retry && !name ? kBadText : kMuted);
		pico4_text::draw(c, u.retry && !name ? t.steam_text("Login_PasswordMismatch", "Incorrect Password") : t.our("setup_wifi_later"),
		                 x + 4, fy + fh + 18, w - 8, kSmall, false);
		footer_buttons(c, f, t,
		               name ? t.steam_text("Button_Continue", "Continue") : t.steam_text("Settings_Internet_Connect", "Connect"),
		               name ? kRight : kIcons, entry_ok(u));
		return;
	}
	page_top(c, f, t, u, u.ssid, wifi, u.wifi == PICO4_WIFI_FAILED ? kBack : PICO4_HIT_NONE);
	const double cx = PICO4_TOUR_W / 2.0, cy = kTopbarH + 120;
	std::string text;
	switch (u.wifi) {
	case PICO4_WIFI_JOINING:
		spinner(c, cx, cy, 40, f.now - u.step_at);
		text = fill(t.steam_text("Settings_Internet_Connecting_To_Network", "Connecting to %1$s..."), u.ssid);
		break;
	case PICO4_WIFI_JOINED:
		chip(c, kCheck, cx - 52, cy - 52, 104, kGoodBg, kGoodText, true);
		text = t.steam_text("Settings_Internet_Connection_Successful", "Connection successful!");
		break;
	default:
		chip(c, kAlert, cx - 52, cy - 52, 104, kBadBg, kBadText, true);
		text = t.steam_text("Settings_Internet_Failed_To_Connect", "Failed to Connect");
		break;
	}
	set(c, kText);
	pico4_text::draw(c, text, kSide, cy + 84, PICO4_TOUR_W - 2 * kSide, 32, true, pico4_text::kCenter);
	if (u.wifi != PICO4_WIFI_FAILED) {
		return;
	}
	const std::string why =
	    u.join == PICO4_JOIN_PASSWORD
	        ? t.steam_text("Login_PasswordMismatch", "Incorrect Password")
	    : u.join == PICO4_JOIN_NOT_FOUND
	        ? fill(t.steam_text("Settings_Internet_Network_Not_Found", "Network not found: %1$s"), u.ssid)
	        : t.steam_text("Settings_Internet_Failed_To_Connect_To_Network", "Failed to connect to the network.");
	set(c, kBadText);
	pico4_text::draw(c, why, kSide, cy + 136, PICO4_TOUR_W - 2 * kSide, kSmall, false, pico4_text::kCenter);
	footer_buttons(c, f, t, t.steam_text("Button_TryAgain", "Try Again"), kRefresh, true);
}

void
draw_setup(cairo_t *c, const Frame &f, State &s, const Texts &t)
{
	Setup &u = s.setup;
	if (u.page == PICO4_SETUP_CONTROLLERS) {
		draw_controllers(c, f, s, t);
		return;
	}
	if (u.page == PICO4_SETUP_IPD) {
		draw_ipd(c, f, s, t);
		return;
	}
	if (u.page == PICO4_SETUP_WIFI && u.wifi != PICO4_WIFI_LIST) {
		draw_wifi_step(c, f, s, t);
		return;
	}
	const double note_y = kListY + kListH + 16;
	switch (u.page) {
	case PICO4_SETUP_LANGUAGE:
		page_top(c, f, t, u, t.language_text(t.language.c_str(), "Steam_Language_Selection_Label", "Select a language"));
		draw_list(c, f, s, t);
		note(c, !s.message.empty() ? s.message : !u.message.empty() ? u.message : t.our("setup_language_note"),
		     !s.message.empty() || u.message_error, note_y);
		footer_buttons(c, f, t, t.steam_text("Button_Continue", "Continue"), kRight, true);
		break;
	case PICO4_SETUP_TIMEZONE:
		page_top(c, f, t, u, t.steam_text("Settings_TimeAndDate_ChooseTimezone_OOBE", "Choose your timezone"));
		draw_list(c, f, s, t);
		note(c, !u.message.empty() ? u.message : t.our("setup_timezone_note"), u.message_error, note_y);
		footer_buttons(c, f, t, t.steam_text("Button_Continue", "Continue"), kRight, true);
		break;
	case PICO4_SETUP_WIFI:
		page_top(c, f, t, u, t.steam_text("Login_Welcome_ChooseYourNetwork", "Choose your network"));
		if (!u.wifi_on) {
			chip(c, kWifi, PICO4_TOUR_W / 2.0 - 52, kTopbarH + 64, 104, kSurface, kMuted, true);
			set(c, kText);
			pico4_text::draw(c, t.our("setup_wifi_off"), kSide, kTopbarH + 200, PICO4_TOUR_W - 2 * kSide, 32, true,
			                 pico4_text::kCenter);
			footer_buttons(c, f, t, t.steam_text("Button_Continue", "Continue"), kRight, true, t.our("setup_wifi_on"), kWifi);
			break;
		}
		draw_list(c, f, s, t);
		if (u.scanned && u.nets.empty()) {
			line_mid(c, t.steam_text("Login_NoNetworksFound", "No networks found"), kSide + 32, kListY + kRowH * 1.5,
			         PICO4_TOUR_W - 2 * kSide - 64, kBody, false, kMuted);
		}
		note(c, u.wifi_message.empty() ? t.our("setup_wifi_later") : u.wifi_message, false, note_y);
		footer_buttons(c, f, t, t.steam_text("Button_Continue", "Continue"), kRight, true,
		               t.steam_text("Settings_Internet_Refresh", "Refresh"), kRefresh);
		break;
	case PICO4_SETUP_READY: {
		page_top(c, f, t, u, t.our("setup_ready_title"));
		const double cx = PICO4_TOUR_W / 2.0;
		chip(c, kCheck, cx - 52, kTopbarH + 48, 104, kGoodBg, kGoodText, true);
		set(c, kText);
		pico4_text::draw(c, t.our("setup_ready_title"), kSide, kTopbarH + 184, PICO4_TOUR_W - 2 * kSide, kH1, true,
		                 pico4_text::kCenter);
		set(c, kMuted);
		pico4_text::draw(c, fill(t.our("setup_ready_text"), t.steam_text("Button_Done", "Done")), kSide + 60, kTopbarH + 244,
		                 PICO4_TOUR_W - 2 * kSide - 120, kBody, false, pico4_text::kCenter);
		footer_buttons(c, f, t, t.steam_text("Button_Done", "Done"), kPlay, true);
		break;
	}
	default: break;
	}
}

void
draw(cairo_surface_t *surface, State &s, const Texts &t, double now = 0)
{
	cairo_t *c = cairo_create(surface);
	pico4_hits_clear(&s.hits);
	Frame f{PICO4_TOUR_W, PICO4_TOUR_H, &s.hits, s.hover, s.pressed, now};
	background(c, f, t.rtl());
	draw_setup(c, f, s, t);
	cairo_destroy(c);
	cairo_surface_flush(surface);
}

int
render(const char *dir, const char *language)
{
	Texts t;
	t.load(language != nullptr ? language : "english");
	cairo_surface_t *surface = cairo_image_surface_create(CAIRO_FORMAT_ARGB32, PICO4_TOUR_W, PICO4_TOUR_H);
	int r = 0;
	pico4_text::recording() = true;
	auto save = [&](State &s, const char *name, double now = 0) {
		draw(surface, s, t, now);
		const std::string file = std::string(dir) + "/" + name + ".png";
		r |= cairo_surface_write_to_png(surface, file.c_str()) != CAIRO_STATUS_SUCCESS;
		r |= pico4_text::overlaps(name) > 0;
	};
	// The first page as each pairing leaves it: none (listening for the left), one, both.
	State s;
	s.known = true;
	s.setup.active = true;
	s.setup.page = PICO4_SETUP_CONTROLLERS;
	s.pairing = 1;
	s.pairing_at = -21;
	save(s, "setup-controllers-none", 0.5);
	s.left = true;
	s.pairing = 2;
	s.hover = kNext;
	save(s, "setup-controllers-one", 0.5);
	s.hover = PICO4_HIT_NONE;
	s.pairing = 0;
	s.right = true;
	save(s, "setup-controllers-both");
	// The setup's other pages, with made-up networks and a lens distance.
	State u;
	u.known = u.left = u.right = true;
	u.setup.active = true;
	u.setup.language = std::max(0, pico4_setup_language_index(t.language.c_str()));
	u.setup.zone = pico4_setup_zone_index("Europe/Paris");
	u.setup.scanned = true;
	const char *nets = "*:Home:82:WPA2\n :Neighbours:61:WPA2\n :Cafe:35:\n :Office 5G:12:WPA2 WPA3\n";
	pico4_setup_network found[8];
	u.setup.nets.assign(found, found + pico4_setup_parse_networks(nets, found, 8));
	u.setup.ipd = 6650;
	Setup &w = u.setup;
	w.page = PICO4_SETUP_IPD;
	save(u, "setup-ipd");
	w.ipd = 6200;
	w.ipd_warning = true;
	save(u, "setup-ipd-close");
	w.ipd = 6050;
	w.ipd_confirmed = true;
	save(u, "setup-ipd-close-ticked");
	w.ipd = 6350;
	w.ipd_warning = w.ipd_confirmed = false;
	w.page = PICO4_SETUP_LANGUAGE;
	w.first = pico4_list_reveal(0, w.language, kListRows, PICO4_SETUP_LANGUAGES);
	u.hover = kRow0 + w.language + 1;
	save(u, "setup-language");
	u.hover = PICO4_HIT_NONE;
	w.first = 9;
	w.message = t.our("setup_language_note");
	save(u, "setup-language-scrolled");
	w.message.clear();
	w.page = PICO4_SETUP_TIMEZONE;
	w.first = pico4_list_reveal(0, w.zone, kListRows, PICO4_SETUP_ZONES);
	save(u, "setup-timezone");
	w.page = PICO4_SETUP_WIFI;
	w.first = 0;
	save(u, "setup-wifi");
	w.wifi_message = t.steam_text("Settings_Internet_Connection_Successful", "Connection successful!");
	save(u, "setup-wifi-joined-list");
	w.wifi_message.clear();
	w.ssid = "Neighbours";
	w.secured = true;
	w.wifi = PICO4_WIFI_PASSWORD;
	w.keyboard = true;
	save(u, "setup-wifi-password-empty", 0.2);
	snprintf(w.entry, sizeof(w.entry), "correct horse");
	save(u, "setup-wifi-password", 0.2);
	w.reveal = true;
	save(u, "setup-wifi-password-shown", 0.2);
	w.reveal = false;
	w.retry = true;
	w.keyboard = false;
	snprintf(w.entry, sizeof(w.entry), "%s", "a long passphrase that no longer fits the field");
	save(u, "setup-wifi-password-again");
	w.retry = false;
	w.hidden = true;
	w.secured = false;
	w.wifi = PICO4_WIFI_NAME;
	snprintf(w.entry, sizeof(w.entry), "Basement");
	save(u, "setup-wifi-name");
	w.hidden = false;
	w.entry[0] = '\0';
	w.wifi = PICO4_WIFI_JOINING;
	w.step_at = 0;
	save(u, "setup-wifi-joining", 0.2);
	w.wifi = PICO4_WIFI_JOINED;
	save(u, "setup-wifi-joined");
	w.wifi = PICO4_WIFI_FAILED;
	w.join = PICO4_JOIN_PASSWORD;
	save(u, "setup-wifi-failed-password");
	w.join = PICO4_JOIN_NOT_FOUND;
	save(u, "setup-wifi-failed-missing");
	w.join = PICO4_JOIN_FAILED;
	save(u, "setup-wifi-failed");
	w.wifi = PICO4_WIFI_LIST;
	w.wifi_on = false;
	save(u, "setup-wifi-off");
	w.wifi_on = true;
	w.page = PICO4_SETUP_READY;
	u.hover = kNext;
	save(u, "setup-ready");
	cairo_surface_destroy(surface);
	return r;
}

//! Seconds from the system UI's overlay to its dashboard mailbox taking messages (2 s measured).
constexpr double kSystemUiSettle = 5.0;

//! Seconds for the keyboard's page to load once started, and for its layout once shown (under 1 s measured).
constexpr double kKeyboardLoad = 2.0;

/*
 * SteamVR's switches for the setup, which its scene application may not throw itself: through
 * pico4-steamvr-switch, a short background application, waited for (at most 15 s).
 */
void
steamvr_switch(const char *what, bool on)
{
	Job job;
	if (!job.start({"pico4-steamvr-switch", what, on ? "on" : "off"})) {
		fprintf(stderr, "pico4-onboarding: pico4-steamvr-switch did not start\n");
		return;
	}
	for (int i = 0; i < 1500 && !job.poll(); i++) {
		usleep(10000);
	}
	if (job.running()) {
		kill(job.pid, SIGKILL);
		while (!job.poll()) {
			usleep(10000);
		}
	}
	printf("pico4-onboarding: %s", job.output.c_str());
	fflush(stdout);
}

/*
 * The setup's own image for the scene: an even dark room, which the room view covers. As a scene
 * application the setup keeps SteamVR's dashboard and its home away while it runs.
 */
struct Scene
{
	Texture eye;
	bool ready = false;

	bool create(const Gpu &gpu)
	{
		if (!texture_create(gpu, eye, 16, 16)) {
			return false;
		}
		cairo_surface_t *surface = cairo_image_surface_create(CAIRO_FORMAT_ARGB32, 16, 16);
		cairo_t *c = cairo_create(surface);
		cairo_set_source_rgb(c, 0.07, 0.08, 0.10);
		cairo_paint(c);
		cairo_destroy(c);
		ready = texture_upload(gpu, eye, surface);
		cairo_surface_destroy(surface);
		return ready;
	}

	//! One frame: wait for SteamVR's frame timing, then the image to both eyes.
	void frame(const Gpu &gpu, vr::IVRCompositor *compositor)
	{
		vr::TrackedDevicePose_t poses[vr::k_unMaxTrackedDeviceCount];
		compositor->WaitGetPoses(poses, vr::k_unMaxTrackedDeviceCount, nullptr, 0);
		vr::VRVulkanTextureData_t data = vulkan_data(gpu, eye);
		vr::Texture_t texture{&data, vr::TextureType_Vulkan, vr::ColorSpace_Auto};
		compositor->Submit(vr::Eye_Left, &texture);
		compositor->Submit(vr::Eye_Right, &texture);
	}
};

} // namespace

int
main(int argc, char **argv)
{
	if ((argc == 3 || argc == 4) && strcmp(argv[1], "--render") == 0) {
		return render(argv[2], argc == 4 ? argv[3] : nullptr);
	}
	signal(SIGPIPE, SIG_IGN);
	signal(SIGTERM, stop_requested);
	signal(SIGINT, stop_requested);

	// The setup runs once, before the first sign-in, as SteamVR's scene application.
	const std::string start_registry = registry();
	if (!pico4_setup_starts(pico4_pairing_oobe_done(start_registry.c_str()), mark_exists("setup-done"))) {
		printf("pico4-onboarding: the setup is done\n");
		return 0;
	}
	Vr vrs;
	const int opened = vr_open("pico4-onboarding", vrs, &g_stop, vr::VRApplication_Scene);
	if (opened != 0) {
		return opened == 2 ? 0 : 1;
	}
	vr::IVROverlay *overlay = vrs.overlay;
	vr::IVRSystem *system = vrs.system;

	Texts texts;
	{
		char lang[32];
		const std::string vdf = registry();
		texts.load(pico4_setup_registry_language(vdf.c_str(), lang, sizeof(lang)) ? lang : "english");
	}
	vr::VROverlayHandle_t front;
	if (overlay->CreateOverlay("pico4.onboarding", "PICO 4 setup", &front) != vr::VROverlayError_None) {
		fprintf(stderr, "pico4-onboarding: no overlay\n");
		return 1;
	}
	vr::HmdVector2_t scale = {{(float)PICO4_TOUR_W, (float)PICO4_TOUR_H}};
	overlay->SetOverlayInputMethod(front, vr::VROverlayInputMethod_Mouse);
	overlay->SetOverlayMouseScale(front, &scale);
	overlay->SetOverlayWidthInMeters(front, PICO4_TOUR_M);
	// The laser reaches the panel outside the dashboard too, and it is drawn over Steam's window.
	overlay->SetOverlayFlag(front, vr::VROverlayFlags_MakeOverlaysInteractiveIfVisible, true);
	// The thumbstick: up and down scroll a list, left and right move the lenses. Smooth scrolling, as
	// gamescope's windows take it: SteamVR's discrete events never reached these panels.
	overlay->SetOverlayFlag(front, vr::VROverlayFlags_SendVRSmoothScrollEvents, true);
	overlay->SetOverlaySortOrder(front, 100);

	cairo_surface_t *surface = cairo_image_surface_create(CAIRO_FORMAT_ARGB32, PICO4_TOUR_W, PICO4_TOUR_H);
	Gpu gpu;
	Texture front_texture;
	if (!gpu_create(gpu, vrs.compositor, "pico4-onboarding") || !texture_create(gpu, front_texture, PICO4_TOUR_W, PICO4_TOUR_H)) {
		fprintf(stderr, "pico4-onboarding: no Vulkan textures\n");
		return 1;
	}
	Scene room;
	vrs.compositor->SetTrackingSpace(vr::TrackingUniverseStanding);
	if (!room.create(gpu)) {
		fprintf(stderr, "pico4-onboarding: no image for the scene\n");
	}
	printf("pico4-onboarding: ready (the setup, as SteamVR's scene)\n");
	fflush(stdout);

	State s;
	pico4_hits_clear(&s.hits);
	Setup &u = s.setup;
	Front placement;
	Request status, pair;
	double next_status = 0, next_oobe = 0, next_texts = 0, next_view_check = 0, next_frame_draw = 0, next_pair_try = 0;
	double systemui_since = 0; //!< when SteamVR's system UI was first seen, 0 before
	double keyboard_warm_at = 0, keyboard_hide_at = 0; //!< the keyboard's first showing, 0 when done
	bool view_pending = false; //!< the setup runs; its room view and closed dashboard still to come
	bool oobe = false;
	bool dirty = true, running = true;
	//! A status answered since the last pairing: the next listening waits for it, or a controller that
	//! reconnected by itself meanwhile would be listened for again, and the status never asked.
	bool status_fresh = false;
	size_t pair_told = 0; //!< the pairing's answers taken so far
	float scroll_x = 0, scroll_y = 0; //!< the thumbstick's scrolling, short of a step
	bool scroll_seen = false;
	double slept = slept_s(); //!< the system's sleep so far: a rise is a wake
	// The client's texts follow its first start (it unpacks itself), and the language a page set.
	std::string texts_language = texts.language;
	bool texts_steam = texts.steam_found;

	auto show = [&]() {
		s.message.clear();
		if (!s.shown) {
			placement.place(overlay, system, front);
			overlay->ShowOverlay(front);
			s.shown = true;
			printf("pico4-onboarding: shown (controllers or setup)\n");
			fflush(stdout);
		}
		dirty = true;
	};
	//! The setup over: SteamVR as it was, then the client (the mark lets it start), and this ends.
	auto finish = [&]() {
		printf("pico4-onboarding: finished setup\n");
		fflush(stdout);
		if (!view_pending) {
			steamvr_switch("roomview", false);
		}
		view_pending = false;
		steamvr_switch("expect-steam", true);
		set_mark("setup-done");
		u.active = false;
		overlay->HideOverlay(front);
		s.shown = false;
		running = false;
	};
	auto start_pairing = [&](int hand) {
		char text[32];
		snprintf(text, sizeof(text), "pair %s %d", hand == 1 ? "left" : "right", PICO4_PAIRING_LISTEN_S);
		if (pair.start(text)) {
			s.pairing = hand;
			s.pairing_at = now_s();
			s.message.clear();
			pair_told = 0;
			status_fresh = false;
		} else {
			s.message = texts.our("controller_radio");
			next_pair_try = now_s() + 3;
		}
		dirty = true;
	};
	auto scan = [&](bool rescan) {
		if (!u.scan_job.running()) {
			u.scan_job.start({"nmcli", "-t", "-f", "IN-USE,SSID,SIGNAL,SECURITY", "device", "wifi", "list", "--rescan",
			                  rescan ? "yes" : "auto"});
		}
		u.next_scan = now_s() + 10;
	};
	/*
	 * SteamVR's keyboard for the field, in its minimal mode: it sends each key to the panel
	 * (VREvent_KeyboardCharInput) and keeps no text of its own, so the field on the panel is the
	 * only one, and what it shows is what is sent.
	 */
	auto keyboard = [&](bool open) {
		if (!open) {
			if (u.keyboard) {
				overlay->HideKeyboard();
				printf("pico4-onboarding: keyboard closed, %d characters typed\n", u.typed);
				fflush(stdout);
			}
			u.keyboard = false;
			return;
		}
		const bool password = u.wifi == PICO4_WIFI_PASSWORD;
		const std::string label = password ? texts.steam_text("Settings_Internet_Enter_Password", "Password")
		                                   : texts.steam_text("Settings_Internet_Enter_NetworkName", "Network Name");
		const vr::EVROverlayError e = overlay->ShowKeyboardForOverlay(
		    front, password ? vr::k_EGamepadTextInputModePassword : vr::k_EGamepadTextInputModeNormal,
		    vr::k_EGamepadTextInputLineModeSingleLine, vr::KeyboardFlag_Minimal | vr::KeyboardFlag_Modal, label.c_str(),
		    PICO4_SETUP_TEXT - 1, "", 0);
		u.keyboard = e == vr::VROverlayError_None;
		u.typed = 0;
		if (!u.keyboard) {
			fprintf(stderr, "pico4-onboarding: no keyboard: %d\n", e);
		}
	};
	//! A Wi-Fi step; the typed text goes when the field's step is left.
	auto wifi_step = [&](enum pico4_setup_wifi_step step) {
		const bool typing = step == PICO4_WIFI_NAME || step == PICO4_WIFI_PASSWORD;
		if (!typing || step != u.wifi) {
			keyboard(false);
		}
		if (!typing && step != PICO4_WIFI_JOINING) {
			memset(u.entry, 0, sizeof(u.entry));
		}
		if (typing && step != u.wifi) {
			memset(u.entry, 0, sizeof(u.entry));
			u.reveal = false;
		}
		u.wifi = step;
		u.step_at = now_s();
		dirty = true;
		if (typing) {
			keyboard(true);
		}
	};
	/*
	 * Join u.ssid: with the password on nmcli's input only, never on a command line. A typed password
	 * replaces the network's profile: nmcli asks again for a stored one with its old value already in
	 * the prompt, and the typed text would follow it.
	 */
	auto connect_network = [&]() {
		std::vector<std::string> argv;
		const bool password = u.entry[0] != '\0';
		if (password) {
			argv = {"sh", "-c", "nmcli connection delete id \"$1\" >/dev/null 2>&1; shift; exec \"$@\"", "sh", u.ssid,
			        "nmcli", "--wait", "45", "--ask"};
		} else {
			argv = {"nmcli", "--wait", "45"};
		}
		argv.insert(argv.end(), {"device", "wifi", "connect", u.ssid});
		if (u.hidden) {
			argv.insert(argv.end(), {"hidden", "yes"});
		}
		const std::string input = password ? std::string(u.entry) + "\n" : std::string();
		if (u.connect_job.start(argv, input)) {
			wifi_step(PICO4_WIFI_JOINING);
		}
		memset(u.entry, 0, sizeof(u.entry));
		dirty = true;
	};
	//! The input page's text sent: the hidden network's name leads to its password.
	auto submit_entry = [&]() {
		if (!entry_ok(u)) {
			return;
		}
		if (u.wifi == PICO4_WIFI_NAME) {
			u.ssid = u.entry;
			u.retry = false;
			wifi_step(PICO4_WIFI_PASSWORD);
		} else {
			keyboard(false);
			connect_network();
		}
	};
	auto enter = [&](enum pico4_setup_page page) {
		keyboard(false);
		memset(u.entry, 0, sizeof(u.entry));
		u.wifi = PICO4_WIFI_LIST;
		u.page = page;
		u.first = 0;
		u.message.clear();
		u.message_error = false;
		s.message.clear();
		s.hover = s.pressed = PICO4_HIT_NONE;
		s.both_at = 0;
		switch (page) {
		case PICO4_SETUP_LANGUAGE: u.first = pico4_list_reveal(0, u.language, kListRows, PICO4_SETUP_LANGUAGES); break;
		case PICO4_SETUP_TIMEZONE:
			u.zone = pico4_setup_zone_index(system_zone().c_str());
			u.first = pico4_list_reveal(0, u.zone, kListRows, PICO4_SETUP_ZONES);
			break;
		case PICO4_SETUP_WIFI:
			u.wifi_message.clear();
			if (!u.radio_job.running()) {
				u.radio_job.start({"nmcli", "-t", "radio", "wifi"});
			}
			scan(false);
			break;
		case PICO4_SETUP_IPD:
			u.ipd_target = -1;
			// A new visit asks again before closer than 62 mm, as PICO OS's panel does.
			u.ipd_warning = u.ipd_confirmed = false;
			if (!u.ipd_job.running()) {
				u.ipd_job.start({"pico4-lens"});
			}
			break;
		default: break;
		}
		dirty = true;
	};
	auto lens = [&](int steps) {
		if (u.ipd < 0) {
			return;
		}
		const int from = u.ipd_target >= 0 ? u.ipd_target : u.ipd;
		bool refused;
		const int to = pico4_setup_ipd_gate(from, pico4_setup_ipd_step(from, steps), u.ipd_confirmed, &refused);
		u.ipd_warning = refused || (u.ipd_warning && to <= PICO4_SETUP_IPD_CLOSE);
		if (to != from) {
			u.ipd_target = to;
		}
		dirty = true;
	};
	//! The slider at @p x: where the lenses go, through the gate below 62 mm.
	auto slide = [&](double x) {
		if (u.ipd < 0) {
			return;
		}
		const int from = u.ipd_target >= 0 ? u.ipd_target : u.ipd;
		const int at = (int)lround(pico4_panel_slider_mm(x, u.slider_x0, u.slider_x1) * 100);
		bool refused;
		const int to = pico4_setup_ipd_gate(from, pico4_setup_ipd_step(at, 0), u.ipd_confirmed, &refused);
		u.ipd_warning = refused || (u.ipd_warning && to <= PICO4_SETUP_IPD_CLOSE);
		u.ipd_target = to;
		dirty = true;
	};
	auto choose_row = [&](int i) {
		if (i < 0 || i >= list_count(u)) {
			return;
		}
		if (u.page == PICO4_SETUP_LANGUAGE && !u.language_job.running()) {
			u.language = i;
			const char *lang = pico4_setup_languages[i].steam;
			if (texts.language != lang) {
				u.language_job.start({"/usr/libexec/pico4/steam-language", lang});
				texts.load(lang);
				texts_language = texts.language;
				u.message = texts.our("setup_language_note");
			}
		} else if (u.page == PICO4_SETUP_TIMEZONE && !u.zone_job.running()) {
			u.zone = i;
			u.zone_job.start({"/usr/bin/steamos-polkit-helpers/steamos-set-timezone", pico4_setup_zones[i].zone});
		} else if (u.page == PICO4_SETUP_WIFI && !u.connect_job.running()) {
			u.retry = false;
			u.wifi_message.clear();
			if (i == (int)u.nets.size()) {
				u.hidden = true;
				u.secured = false; // unknown until it answers: the password may stay empty
				u.ssid.clear();
				wifi_step(PICO4_WIFI_NAME);
				return;
			}
			const pico4_setup_network &n = u.nets[(size_t)i];
			if (n.active) {
				return;
			}
			u.hidden = false;
			u.secured = n.secured;
			u.ssid = n.ssid;
			if (n.secured) {
				wifi_step(PICO4_WIFI_PASSWORD);
			} else {
				connect_network();
			}
		}
		dirty = true;
	};
	//! What a control does once let go on.
	auto act = [&](int id) {
		if (id >= kRow0) {
			choose_row(id - kRow0);
			return;
		}
		if (u.page == PICO4_SETUP_WIFI && u.wifi != PICO4_WIFI_LIST) {
			// Past the list: Back to it, the main button sends the field or tries again.
			if (id == kField && !u.keyboard) {
				keyboard(true);
			} else if (id == kShowPassword) {
				u.reveal = !u.reveal;
			} else if (u.wifi == PICO4_WIFI_JOINING || u.wifi == PICO4_WIFI_JOINED) {
				return;
			} else if (id == kBack) {
				wifi_step(PICO4_WIFI_LIST);
				scan(false);
			} else if (id == kNext && u.wifi == PICO4_WIFI_FAILED) {
				u.retry = u.join == PICO4_JOIN_PASSWORD;
				if (u.secured || u.hidden) {
					wifi_step(PICO4_WIFI_PASSWORD);
				} else {
					connect_network();
				}
			} else if (id == kNext) {
				submit_entry();
			}
			dirty = true;
			return;
		}
		switch (id) {
		case kBack: enter(pico4_setup_back(u.page)); break;
		case kNext: {
			const enum pico4_setup_page next = pico4_setup_next(u.page);
			if (next == PICO4_SETUP_PAGES) {
				finish();
			} else {
				enter(next);
			}
			break;
		}
		case kMiddle:
			if (u.page == PICO4_SETUP_WIFI && !u.wifi_on) {
				u.radio_job.start({"nmcli", "radio", "wifi", "on"});
			} else if (u.page == PICO4_SETUP_WIFI) {
				scan(true);
			}
			break;
		case kLensMinus: lens(-1); break;
		case kLensPlus: lens(1); break;
		case kLensWarning: u.ipd_confirmed = !u.ipd_confirmed; break;
		default: break;
		}
		dirty = true;
	};

	while (running && !g_stop) {
		const double now = now_s();
		if (const double sl = slept_s(); sl > slept + kWokeS) {
			// Woken up: the driver powered the controllers' radio off for the sleep, and they reconnect
			// by themselves; a listening started meanwhile would turn the returning one away.
			next_pair_try = std::max(next_pair_try, now + PICO4_PAIRING_WAIT_S);
			slept = sl;
		}
		vr::VREvent_t e;
		while (overlay->PollNextOverlayEvent(front, &e, sizeof(e))) {
			const bool typing = u.active && (u.wifi == PICO4_WIFI_NAME || u.wifi == PICO4_WIFI_PASSWORD);
			if (e.eventType == vr::VREvent_KeyboardCharInput) {
				char input[sizeof(e.data.keyboard.cNewInput) + 1] = {0};
				memcpy(input, e.data.keyboard.cNewInput, sizeof(e.data.keyboard.cNewInput));
				if (typing && pico4_setup_text_input(u.entry, sizeof(u.entry), input)) {
					submit_entry();
				}
				u.typed++;
				memset(input, 0, sizeof(input));
				memset(e.data.keyboard.cNewInput, 0, sizeof(e.data.keyboard.cNewInput));
				dirty = true;
				continue;
			}
			if (e.eventType == vr::VREvent_KeyboardDone) {
				if (typing && entry_ok(u)) {
					submit_entry();
				} else {
					keyboard(false);
				}
				dirty = true;
				continue;
			}
			if (e.eventType == vr::VREvent_KeyboardClosed) {
				if (u.keyboard) {
					printf("pico4-onboarding: keyboard closed, %d characters typed\n", u.typed);
					fflush(stdout);
				}
				u.keyboard = false;
				dirty = true;
				continue;
			}
			if (!u.active) {
				continue;
			}
			const double x = mirror_x(e.data.mouse.x, PICO4_TOUR_W, texts.rtl());
			const double y = PICO4_TOUR_H - e.data.mouse.y; // SteamVR's y points up
			switch (e.eventType) {
			case vr::VREvent_MouseMove: {
				const int at = pico4_hits_at(&s.hits, x, y);
				if (at != s.hover) {
					s.hover = at;
					dirty = true;
				}
				if (u.ipd_drag) {
					slide(x);
				}
				break;
			}
			case vr::VREvent_FocusLeave:
				s.hover = PICO4_HIT_NONE;
				scroll_x = scroll_y = 0;
				dirty = true;
				break;
			case vr::VREvent_MouseButtonDown:
				s.pressed = s.hover = pico4_hits_at(&s.hits, x, y);
				if (s.pressed == kLensSlider) {
					u.ipd_drag = true;
					slide(x);
				}
				dirty = true;
				break;
			case vr::VREvent_MouseButtonUp: {
				const int was = s.pressed;
				s.pressed = PICO4_HIT_NONE;
				if (u.ipd_drag) {
					u.ipd_drag = false;
				} else if (was != PICO4_HIT_NONE && was == pico4_hits_at(&s.hits, x, y)) {
					act(was);
				}
				dirty = true;
				break;
			}
			case vr::VREvent_ScrollSmooth: {
				// Up and down scroll a list, left and right move the lenses (positive: up, left).
				const float dx = e.data.scroll.xdelta, dy = e.data.scroll.ydelta;
				if (!scroll_seen) {
					scroll_seen = true;
					printf("pico4-onboarding: the thumbstick scrolls (%.2f, %.2f)\n", dx, dy);
					fflush(stdout);
				}
				const bool across = fabsf(dx) > fabsf(dy);
				const int down = across ? 0 : -pico4_scroll_steps(&scroll_y, dy);
				// The knob follows the stick, on a mirrored page (its distance growing to the left) too.
				const int wider = across ? (texts.rtl() ? 1 : -1) * pico4_scroll_steps(&scroll_x, dx) : 0;
				if (u.page == PICO4_SETUP_IPD && wider != 0) {
					lens(wider);
				} else if (down != 0 && list_count(u) > 0) {
					u.first = pico4_list_scroll(u.first, down, kListRows, list_count(u));
					dirty = true;
				}
				break;
			}
			default: break;
			}
		}
		while (system->PollNextEvent(&e, sizeof(e))) {
			if (e.eventType == vr::VREvent_Quit) {
				system->AcknowledgeQuit_Exiting();
				running = false;
			} else if (e.eventType == vr::VREvent_TrackedDeviceUserInteractionStarted &&
			           e.trackedDeviceIndex == vr::k_unTrackedDeviceIndex_Hmd && s.shown) {
				// Put on (the wear sensor): the panel came up wherever the headset lay; in front again.
				placement.place(overlay, system, front);
				printf("pico4-onboarding: put on, the panel in front\n");
				fflush(stdout);
			}
		}

		// The setup's jobs.
		if (u.language_job.poll() && u.language_job.status != 0) {
			fprintf(stderr, "pico4-onboarding: steam-language: %s\n", u.language_job.output.c_str());
		}
		if (u.zone_job.poll() && u.zone_job.status != 0) {
			fprintf(stderr, "pico4-onboarding: steamos-set-timezone: %s\n", u.zone_job.output.c_str());
			u.message = texts.our("setup_timezone_failed");
			u.message_error = true;
			dirty = true;
		}
		if (u.radio_job.poll()) {
			const bool was = u.wifi_on;
			u.wifi_on = u.radio_job.output.rfind("disabled", 0) != 0;
			if (u.wifi_on && !was) {
				scan(true);
			}
			dirty = true;
		}
		if (u.scan_job.poll()) {
			if (u.scan_job.status == 0) {
				pico4_setup_network found[32];
				u.nets.assign(found, found + pico4_setup_parse_networks(u.scan_job.output.c_str(), found, 32));
				u.first = pico4_list_scroll(u.first, 0, kListRows, list_count(u));
			}
			u.scanned = true;
			dirty = true;
		}
		if (u.connect_job.poll()) {
			u.join = pico4_setup_join_result(u.connect_job.status, u.connect_job.output.c_str());
			if (u.join == PICO4_JOIN_OK) {
				wifi_step(PICO4_WIFI_JOINED);
			} else {
				const std::string &out = u.connect_job.output;
				fprintf(stderr, "pico4-onboarding: nmcli connect %s failed (%d): %s\n", u.ssid.c_str(), u.connect_job.status,
				        out.substr(0, out.find('\n')).c_str());
				wifi_step(PICO4_WIFI_FAILED);
				if (u.join == PICO4_JOIN_PASSWORD && !u.forget_job.running()) {
					// nmcli kept the refused password in a new profile, which the next attempt would
					// try first: gone, the next password starts afresh.
					u.forget_job.start({"nmcli", "connection", "delete", "id", u.ssid});
				}
			}
			scan(false);
			dirty = true;
		}
		u.forget_job.poll();
		if (u.wifi == PICO4_WIFI_JOINED && now - u.step_at >= 1.5) {
			// Joined: the list again, the network marked as in use.
			u.wifi_message = texts.steam_text("Settings_Internet_Connection_Successful", "Connection successful!");
			wifi_step(PICO4_WIFI_LIST);
		}
		// What moves: the spinners, the caret, the pairing's countdown.
		const bool moving = u.wifi == PICO4_WIFI_JOINING || u.keyboard || (u.page == PICO4_SETUP_CONTROLLERS && (s.pairing != 0 || !s.known));
		if (u.active && moving && now >= next_frame_draw) {
			next_frame_draw = now + 1.0 / 15;
			dirty = true;
		}
		if (u.active && u.page == PICO4_SETUP_WIFI && u.wifi_on && now >= u.next_scan && !u.connect_job.running()) {
			scan(false);
		}
		if (u.ipd_job.poll()) {
			const int ipd = pico4_setup_parse_ipd(u.ipd_job.output.c_str());
			if (ipd >= 0) {
				u.ipd = ipd;
			}
			if (u.ipd_target == u.ipd || (u.ipd_target >= 0 && ipd < 0)) {
				u.ipd_target = -1;
			}
			dirty = true;
		}
		if (u.ipd_target >= 0 && u.ipd >= 0 && u.ipd_target != u.ipd && !u.ipd_job.running() && !u.ipd_drag) {
			char mm[16];
			snprintf(mm, sizeof(mm), "%d.%02d", u.ipd_target / 100, u.ipd_target % 100);
			u.ipd_job.start({"pico4-lens", "set", mm});
			u.ipd = u.ipd_target; // shown at once; the answer corrects it
		}

		// The controllers' state from the driver, while no pairing holds its socket.
		if (!pair.active() && !status.active() && now >= next_status) {
			next_status = now + 2;
			status.start("status");
		}
		if (status.poll() && status.done) {
			bool left, right, left_paired, right_paired;
			if (!status.answers.empty() && pico4_pairing_parse_status(status.answers[0].c_str(), &left, &right,
			                                                          &left_paired, &right_paired)) {
				dirty = dirty || !s.known || left != s.left || right != s.right;
				s.known = true;
				s.left = left;
				s.right = right;
				s.left_paired = left_paired;
				s.right_paired = right_paired;
				status_fresh = true;
			}
			status.answers.clear();
		}
		if (pair.poll()) {
			// The other hand reconnecting by itself while this one is listened for.
			for (; pair_told < pair.answers.size(); pair_told++) {
				const int other = pico4_pairing_connected(pair.answers[pair_told].c_str());
				if (other != 0) {
					(other == 1 ? s.left : s.right) = true;
					dirty = true;
				}
			}
		}
		if (pair.done && s.pairing != 0) {
			const int result = pair.answers.empty() ? -1 : pico4_pairing_answer(pair.answers.back().c_str());
			if (result == 1) {
				// Connected now, before the next status: the next listening takes the other hand.
				(s.pairing == 1 ? s.left : s.right) = true;
			}
			s.pairing = 0;
			next_status = 0; // the new state, now
			dirty = true;
		}
		// The pairing page listens by itself, hand after hand, until both are there (a paired controller
		// away is waited for: a listening would make the station forget it); elsewhere, with no controller left
		// (switched off meanwhile), nothing can point at the panel: back to it.
		if (u.active && s.known && status_fresh && s.pairing == 0 && !pair.active() && !(s.left && s.right) &&
		    now >= next_pair_try) {
			if (u.page == PICO4_SETUP_CONTROLLERS) {
				const int hand =
				    pico4_pairing_hands_free(!s.left && pico4_pairing_may_listen(s.left_paired),
				                             !s.right && pico4_pairing_may_listen(s.right_paired),
				                             s.last_hands_free);
				if (hand != 0) {
					s.last_hands_free = hand;
					start_pairing(hand);
				}
			} else if (!s.left && !s.right) {
				enter(PICO4_SETUP_CONTROLLERS);
			}
		}
		// Both there: a moment to see it, then the lenses.
		if (u.active && u.page == PICO4_SETUP_CONTROLLERS && s.left && s.right) {
			if (s.both_at == 0) {
				s.both_at = now;
				dirty = true;
			} else if (now - s.both_at >= kBothShown) {
				enter(PICO4_SETUP_IPD);
			}
		}
		if (now >= next_oobe) {
			next_oobe = now + 5;
			const std::string vdf = registry();
			oobe = pico4_pairing_oobe_done(vdf.c_str());
		}
		if (now >= next_texts && !texts_steam) {
			// The client's files arrive with its first start.
			next_texts = now + 10;
			texts.load(texts_language);
			texts_steam = texts.steam_found;
			dirty = dirty || texts_steam;
		}
		// The setup: as soon as the driver says where the controllers are, unless signed in meanwhile.
		if (!u.active && oobe) {
			running = false;
		}
		if (s.known && !u.active && running) {
			show();
			u.active = true;
			u.language = std::max(0, pico4_setup_language_index(texts.language.c_str()));
			enter(pico4_setup_first(s.left, s.right));
			printf("pico4-onboarding: setup started in %s\n", texts.language.c_str());
			fflush(stdout);
			// SteamVR waits for nobody meanwhile; the room view follows once its system UI is up.
			steamvr_switch("expect-steam", false);
			view_pending = true;
		}
		// SteamVR's system UI sets the room view as it starts and opens its dashboard: the wearer's
		// view is switched only after it, once its mailboxes are open (a few seconds on).
		if (u.active && view_pending && now >= next_view_check) {
			next_view_check = now + 0.5;
			vr::VROverlayHandle_t systemui = vr::k_ulOverlayHandleInvalid;
			if (systemui_since == 0 && overlay->FindOverlay("system.systemui", &systemui) == vr::VROverlayError_None) {
				systemui_since = now;
			}
			if (systemui_since != 0 && now - systemui_since >= kSystemUiSettle) {
				steamvr_switch("dashboard", false);
				steamvr_switch("roomview", true);
				steamvr_switch("keyboard", true); // ready, its page loaded, before the password page
				view_pending = false;
				keyboard_warm_at = now + kKeyboardLoad;
			}
		}
		// SteamVR's keyboard loads its keys' layout at its first showing and passes on no key during
		// that one: it is shown once, early (the headset is seldom worn yet), so the field gets the
		// second showing on.
		if (keyboard_warm_at != 0 && now >= keyboard_warm_at) {
			keyboard_warm_at = 0;
			if (!u.keyboard && overlay->ShowKeyboardForOverlay(front, vr::k_EGamepadTextInputModeNormal,
			                                                   vr::k_EGamepadTextInputLineModeSingleLine,
			                                                   vr::KeyboardFlag_Minimal, "", 1, "", 0) == vr::VROverlayError_None) {
				keyboard_hide_at = now + kKeyboardLoad;
			}
		}
		if (keyboard_hide_at != 0 && now >= keyboard_hide_at) {
			keyboard_hide_at = 0;
			if (!u.keyboard) {
				overlay->HideKeyboard();
				printf("pico4-onboarding: keyboard shown once, its layout loaded\n");
				fflush(stdout);
			}
		}
		if (u.active && oobe) {
			// Signed in meanwhile (from Steam's window): the setup is over.
			finish();
		}
		// The panel follows the view as Steam's window does, a second after it left it.
		if (s.shown) {
			placement.follow(overlay, system, front, now);
		}
		if (dirty && s.shown) {
			draw(surface, s, texts, now);
			if (!texture_show(gpu, front_texture, surface, overlay, front)) {
				fprintf(stderr, "pico4-onboarding: image not accepted\n");
			}
			dirty = false;
		}
		if (room.ready) {
			room.frame(gpu, vrs.compositor);
		} else {
			usleep(16000);
		}
	}
	pair.finish();
	status.finish();
	cairo_surface_destroy(surface);
	overlay->DestroyOverlay(front);
	vrs.shutdown();
	return 0;
}
