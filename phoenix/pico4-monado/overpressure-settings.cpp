// Copyright 2026, overpressure contributors.
// SPDX-License-Identifier: BSL-1.0
/*
 * overpressure-settings: Overpressure Settings, a tab in SteamVR's dashboard (docs/session.md#settings)
 * for what the PICO 4 cannot do the Steam Frame's way, in the overpressure client's look
 * (pico4_ui.hpp): a home with the headset and a tile for each page, each page with its way back.
 *
 * - Lens distance. The lenses have no wheel, and SteamVR shows the IPD when it changes but has no
 *   control that sets it: a slider, buttons for half a millimetre, the thumbstick (left and right),
 *   and four presets for people taking turns (a press moves the lenses, holding one stores the
 *   distance in it), from 58 to 72 mm as on PICO OS: closer than 62 mm only after its warning's box
 *   is ticked (pico4_panel_gate). pico4-lens moves the lenses, and the driver hands the new distance
 *   to SteamVR.
 * - Controllers. SteamVR cannot pair the PICO 4's controllers: each one's state, and Pair for a
 *   missing one, through the driver's pairing socket (pico4_station.h), while the page says what to
 *   press. With no controller connected 20 s after the start, the laser cannot reach anything: the
 *   pairing comes up in front of the wearer and the station listens for one controller after the
 *   other (pico4_pair_ui.hpp, as the setup's first step). pico4-onboarding pairs them itself during
 *   the first-run setup.
 * - Updates. The system's updates come from overpressure's updater, not Valve's: the installed
 *   release, a newer one on its channel with its notes, the download's progress (it goes on with the
 *   dashboard closed), Restart and install, and a failure's reason with Try again. The page reads
 *   `overpressure-update status` while it shows and starts the updater's units
 *   (overpressure-update@STEP.service), which the session may start (overpressure-base's polkit rule).
 * - About. Every part's version in one list: the system's release and commit, overpressure, the
 *   recovery, the packages release, the kernel, SteamVR, Mesa and the headset's driver.
 *
 * In Steam's language, with the texts of pico4-onboarding.strings. Nothing of Valve's is linked:
 * libopenvr_api.so is opened at run time.
 *
 *   overpressure-settings [--render DIR [LANGUAGE]]
 *
 * --render draws the pages into DIR as PNG files, without SteamVR, in LANGUAGE (Steam's name), and
 * fails when two of a page's texts overlap.
 */
#include "pico4_pair_ui.hpp"
#include "pico4_pairing.h"
#include "pico4_panels.hpp"
#include "pico4_settings.h"
#include "pico4_ui.hpp"

#include <dirent.h>
#include <fcntl.h>
#include <sys/utsname.h>
#include <sys/wait.h>
#include <unistd.h>

#include <cstdlib>
#include <cstring>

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

//! Seconds both controllers stay shown on the panel in front before it goes.
constexpr double kBothShown = 3.0;

//! The controls, as their boxes register while a page draws (pico4_ui_hits.h).
enum Id
{
	kBack = 1,
	kTileLenses,
	kTileControllers,
	kTileUpdates,
	kTileAbout,
	kHeaderUpdate,
	kLensMinus,
	kLensPlus,
	kLensSlider,
	kLensWarning,
	kPreset0,
	kPairLeft = kPreset0 + PICO4_PANEL_PRESETS,
	kPairRight,
	kUnpairLeft,
	kUnpairRight,
	kUnpairCancel,
	kUnpairConfirm,
	kUpdateAction,
	kFrontClose,
};

struct Lenses
{
	double mm = 0;      //!< What the driver reports; 0 before the first reading.
	double target = 0;  //!< Where the lenses are going, or a slider being dragged; 0: nowhere.
	double presets[PICO4_PANEL_PRESETS] = {};
	int pressed_preset = -1;
	bool stored = false; //!< The pressed preset was just stored.
	double pressed_at = 0;
	const char *message = nullptr; //!< a failure's text key
	pid_t mover = -1;
	double pending = 0; //!< A move asked for while another one runs.
	bool warning = false;   //!< The warning below 62 mm shows (pico4_panel_warning_after).
	bool confirmed = false; //!< Its box is ticked: closer than 62 mm goes, until the page closes.
	double drag_from = 0;   //!< Where the slider's drag started; 0: no drag.
	double slider_x0 = 0, slider_x1 = 1; //!< The slider's ends, as last drawn.
};

struct Controllers
{
	bool known = false; //!< The driver answered a status.
	bool left = false, right = false;
	bool left_paired = false, right_paired = false; //!< connected, or paired but away
	int pairing = 0; //!< The hand being paired: 1 left, 2 right.
	double pairing_at = 0;
	int last_hands_free = 0;
	bool hands_free = false; //!< Pairing started because no controller was there.
	const char *message = nullptr; //!< a failure's text key
	int battery[2] = {-1, -1}; //!< each hand's battery level (0-5) while connected, -1 unknown
	int confirm = 0;   //!< The hand whose Unpair waits for its confirmation: 1 left, 2 right.
	int unpairing = 0; //!< The hand being unpaired: asked, then the driver's request running.
};

//! The notice in front of the wearer: its text key, and when it came up (0: none showing).
struct Notice
{
	const char *key = nullptr;
	double at = 0;
};

//! A program run beside the loop: its output read as it comes, its end found without waiting.
struct Child
{
	pid_t pid = -1;
	int fd = -1;
	std::string out;
	int status = -1; //!< its exit status once it ended; -1 for a signal

	//! Start @p argv (stdout kept with @p capture, else dropped); false when it could not start.
	bool start(const char *const argv[], bool capture)
	{
		int p[2] = {-1, -1};
		if (capture && pipe2(p, O_CLOEXEC) != 0) {
			return false;
		}
		pid = fork();
		if (pid == 0) {
			const int null = open("/dev/null", O_RDWR);
			dup2(capture ? p[1] : null, 1);
			dup2(null, 2);
			execvp(argv[0], const_cast<char *const *>(argv));
			_exit(127);
		}
		if (capture) {
			close(p[1]);
			if (pid < 0) {
				close(p[0]);
			} else {
				fcntl(p[0], F_SETFL, O_NONBLOCK);
				fd = p[0];
			}
		}
		out.clear();
		status = -1;
		return pid > 0;
	}

	//! True once it ended, in this call: its output is in out, its exit status in status.
	bool poll()
	{
		if (pid <= 0) {
			return false;
		}
		if (fd >= 0) {
			char buf[4096];
			ssize_t n;
			while ((n = read(fd, buf, sizeof(buf))) > 0) {
				out.append(buf, (size_t)n);
			}
			if (n == 0) {
				close(fd);
				fd = -1;
			}
		}
		int st;
		if (fd >= 0 || waitpid(pid, &st, WNOHANG) != pid) {
			return false;
		}
		pid = -1;
		status = WIFEXITED(st) ? WEXITSTATUS(st) : -1;
		return true;
	}

	bool active() const { return pid > 0; }
};

struct Updates
{
	struct pico4_updates status = {};
	const char *message = nullptr; //!< a failure's text key
	Child reader;  //!< overpressure-update status
	Child starter; //!< systemctl start of a step's unit
	double next = 0; //!< when to read the status again
	long long started = 0; //!< when a step's button was let go (seconds since 1970), until the updater answers
	double animated = 0;   //!< when the moving parts were last drawn
};

//! Every part's version, read when the About page opens (and the release for the home's facts).
struct About
{
	std::string release, commit, overpressure, flavour, recovery, packages, kernel, linux_release, steamvr, mesa, driver;
	int first = 0; //!< the list's first row shown
};

struct State
{
	enum pico4_settings_page page = PICO4_SETTINGS_HOME;
	Lenses lens;
	Controllers ctl;
	Updates up;
	About about;
	struct pico4_hits hits;       //!< the tab's controls, as last drawn
	struct pico4_hits front_hits; //!< the panel in front's
	int hover = PICO4_HIT_NONE, pressed = PICO4_HIT_NONE;
	int front_hover = PICO4_HIT_NONE, front_pressed = PICO4_HIT_NONE;
};

//! Seconds a step shows from its press without the updater's word, before the old status counts again.
constexpr long long kStepHold = 10;
//! Seconds between frames of what moves.
constexpr double kAnimation = 1.0 / 15;
//! The About list's rows shown at once.
constexpr int kAboutRows = 6;

std::string
presets_path()
{
	const std::string config = home_path("/.config"), dir = config + "/pico4-lens";
	mkdir(config.c_str(), 0755);
	mkdir(dir.c_str(), 0755);
	return dir + "/presets";
}

// -- Reading what the About page and the home show -----------------------------------------------------

//! The version of the first of @p names that pacman's database of the image holds, "" when none.
std::string
package_version(std::initializer_list<const char *> names)
{
	for (const char *db : {"/usr/lib/holo/pacmandb/local", "/var/lib/pacman/local"}) {
		DIR *d = opendir(db);
		if (d == nullptr) {
			continue;
		}
		std::string found;
		while (dirent *e = readdir(d)) {
			char v[96];
			for (const char *name : names) {
				if (found.empty() && pico4_about_package(e->d_name, name, v, sizeof(v))) {
					found = v;
				}
			}
		}
		closedir(d);
		if (!found.empty()) {
			return found;
		}
	}
	return "";
}

std::string
json_text(const std::string &json, const char *key)
{
	char out[160];
	return pico4_json_field(json.c_str(), key, out, sizeof(out)) ? out : "";
}

std::string
version_value(const std::string &file, const char *key)
{
	char out[160];
	return pico4_about_value(file.c_str(), key, out, sizeof(out)) ? out : "";
}

void
read_about(About &a, bool everything)
{
	const std::string release = read_file("/usr/lib/overpressure/release.json"), version = read_file("/usr/share/pico4/version");
	a.release = json_text(release, "version");
	a.commit = json_text(release, "commit");
	a.overpressure = json_text(release, "overpressure");
	a.flavour = json_text(release, "flavour");
	if (a.release.empty()) {
		a.release = version_value(version, "version");
	}
	if (!everything) {
		return;
	}
	a.recovery = json_text(read_file("/data/var/lib/overpressure/recovery.json"), "overpressure");
	a.packages = version_value(version, "packages");
	a.kernel = version_value(version, "kernel");
	struct utsname u;
	a.linux_release = uname(&u) == 0 ? u.release : "";
	a.steamvr = package_version({"deckard-steamvr-rel", "steamvr"});
	a.mesa = package_version({"deckard-mesa-linux-aarch64", "mesa"});
	a.driver = package_version({"pico4-monado"});
}

//! The system's name as the owner knows it: its flavour.
std::string
flavour_name(const std::string &key)
{
	return key == "overpressure-os" ? "overpressure OS" : "SteamOS";
}

// -- Lenses ---------------------------------------------------------------------------------------------

void
start_move(Lenses &l, double mm)
{
	if (l.mover > 0) {
		l.pending = mm;
		return;
	}
	char value[16];
	snprintf(value, sizeof(value), "%.2f", mm);
	pid_t pid = fork();
	if (pid == 0) {
		int null = open("/dev/null", O_WRONLY);
		dup2(null, 1);
		execlp("pico4-lens", "pico4-lens", "set", value, (char *)nullptr);
		_exit(127);
	}
	if (pid < 0) {
		l.message = "lens_move_failed";
		return;
	}
	l.mover = pid;
	l.target = mm;
	l.message = nullptr;
}

//! A move from @p from to @p mm through the gate below 62 mm: held there, it shows the warning instead.
void
request_move(Lenses &l, double from, double mm)
{
	bool refused;
	const double to = pico4_panel_gate(from, mm, l.confirmed, &refused);
	l.warning = pico4_panel_warning_after(l.warning, refused, to);
	if (fabs(to - from) >= 0.01) {
		start_move(l, to);
	}
}

//! True when the move ended in this call.
bool
reap_mover(Lenses &l)
{
	int status;
	if (l.mover <= 0 || waitpid(l.mover, &status, WNOHANG) != l.mover) {
		return false;
	}
	l.mover = -1;
	if (!(WIFEXITED(status) && WEXITSTATUS(status) == 0)) {
		l.message = "lens_not_reached";
	}
	if (l.pending > 0) {
		const double next = l.pending;
		l.pending = 0;
		start_move(l, next);
	}
	return true;
}

//! The distance shown: where the lenses go, else where they are.
double
shown_mm(const Lenses &l)
{
	return l.target > 0 ? l.target : l.mm;
}

// -- Updates -----------------------------------------------------------------------------------------

//! Start the updater's step @p step (its unit, which the session may start), without waiting for it.
void
start_step(Updates &u, const char *step)
{
	const std::string unit = std::string("overpressure-update@") + step + ".service";
	const char *const argv[] = {"systemctl", "start", "--no-block", unit.c_str(), nullptr};
	if (!u.starter.start(argv, false)) {
		u.message = "updates_start_failed";
		return;
	}
	// The step shows at once; the updater's own status takes over as soon as it writes one.
	u.message = nullptr;
	u.started = (long long)time(nullptr);
	u.status.state = pico4_updates_starting(step);
	u.status.part[0] = '\0';
	u.status.done = u.status.total = 0;
	u.next = 0;
}

//! Whether the updates page shows something that moves: a step whose progress cannot be measured (yet).
bool
updates_moving(const struct pico4_updates &s)
{
	return s.state == PICO4_UPDATES_CHECKING || s.state == PICO4_UPDATES_INSTALLING || s.state == PICO4_UPDATES_UNKNOWN ||
	       (s.state == PICO4_UPDATES_DOWNLOADING && s.total <= 0);
}

//! A newer release waits: offered, or downloaded and ready.
bool
update_waits(const struct pico4_updates &s)
{
	return s.state == PICO4_UPDATES_AVAILABLE || s.state == PICO4_UPDATES_READY;
}

//! The text key naming a download's part (the updater's status), nullptr for one this page does not know.
const char *
updates_part(const char *part)
{
	return strcmp(part, "update") == 0     ? "updates_part_update"
	       : strcmp(part, "kernel") == 0   ? "updates_part_kernel"
	       : strcmp(part, "packages") == 0 ? "updates_part_packages"
	                                       : nullptr;
}

// -- Drawing ------------------------------------------------------------------------------------------

constexpr double kColX = 80, kColW = PICO4_SETTINGS_W - 2 * kColX; //!< a page's column
constexpr double kContentY = kTopbarH + 24;

//! The home: the headset with its facts (and a waiting update), a tile for each page, the controllers' state.
void
draw_home(cairo_t *c, const Frame &f, const State &s, const Texts &t)
{
	topbar(c, f, t.our("settings_title"), "", PICO4_HIT_NONE, kIcons, "");
	const double x = 64, y = kTopbarH + 32, art = 104;
	headset_art(c, x, y, art);
	set(c, kText);
	pico4_text::line(c, "PICO 4", x + art + 28, y + 4, 520, 40, true);
	std::string facts = flavour_name(s.about.flavour);
	if (!s.about.release.empty()) {
		facts += "  \xC2\xB7  " + s.about.release;
	}
	if (shown_mm(s.lens) > 0) {
		char mm[32];
		snprintf(mm, sizeof(mm), "  \xC2\xB7  %.1f mm", shown_mm(s.lens));
		facts += mm;
	}
	set(c, kMuted);
	pico4_text::line(c, facts, x + art + 28, y + 62, 560, kSmall, false);
	if (update_waits(s.up.status) && s.up.status.version[0] != '\0') {
		const std::string label = fill(t.our("updates_update_to"), s.up.status.version);
		const double bw = text_width(c, label, kButtonText, true) + 28 + 12 + 64;
		button(c, f, kHeaderUpdate, f.w - 64 - bw, y + (art - kButtonH) / 2, bw, label, kUpdate, kUp);
	}
	// The tiles.
	const struct
	{
		int id;
		Icon icon;
		const char *key;
	} tiles[] = {{kTileLenses, kLenses, "setup_ipd_title"},
	             {kTileControllers, kController, "controllers_title"},
	             {kTileUpdates, kDownload, "updates_title"},
	             {kTileAbout, kInfo, "about_title"}};
	const double ty = y + art + 48, th = 200, gap = 24, tw = (f.w - 2 * x - 3 * gap) / 4;
	for (int i = 0; i < 4; i++) {
		const double tx = x + i * (tw + gap);
		const bool hover = f.hover == tiles[i].id || f.pressed == tiles[i].id;
		fill_box(c, tx, ty, tw, th, kTileR, hover ? kHover : kPanel);
		if (hover) {
			hover_ring(c, tx, ty, tw, th, kTileR);
		}
		chip(c, tiles[i].icon, tx + (tw - 72) / 2, ty + 36, 72, kSurface, kText);
		set(c, kText);
		pico4_text::draw(c, t.our(tiles[i].key), tx + 12, ty + 128, tw - 24, kButtonText, true, pico4_text::kCenter);
		if (tiles[i].id == kTileUpdates && update_waits(s.up.status)) {
			cairo_arc(c, tx + tw - 30, ty + 30, 14, 0, 2 * M_PI);
			set(c, kUpdateBg);
			cairo_fill(c);
			line_mid(c, "1", tx + tw - 35, ty + 30, 20, 18, true, kUpdateText);
		}
		pico4_hits_add(f.hits, tiles[i].id, tx, ty, tw, th);
	}
	// The controllers' state, in a line under them.
	if (s.ctl.known) {
		const bool both = s.ctl.left && s.ctl.right;
		const double ly = ty + th + 40;
		cairo_arc(c, x + 6, ly, 6, 0, 2 * M_PI);
		set(c, both ? kGreen : kOrange);
		cairo_fill(c);
		line_mid(c, t.our(both ? "home_controllers_both" : "home_controller_missing"), x + 24, ly, 700, kSmall, false, kMuted);
	}
}

//! The lens distance: the distance large, the warning's room, −, the slider and +; then the presets.
void
draw_lenses(cairo_t *c, const Frame &f, State &s, const Texts &t)
{
	Lenses &l = s.lens;
	topbar(c, f, t.our("setup_ipd_title"), t.our("settings_title"), kBack, kStick, t.our("thumb_lr"));
	const double shown = shown_mm(l);
	const double gy = kContentY, gh = 304, pad = 32;
	group(c, kColX, gy, kColW, gh);
	char value[32];
	snprintf(value, sizeof(value), shown > 0 ? "%.1f" : "\xE2\x80\x94", shown);
	const bool close = shown > 0 && shown < PICO4_PANEL_MM_CLOSE;
	set(c, close ? kOrange : kText);
	pico4_text::line(c, value, kColX + pad, gy + 18, 300, 60, true);
	const double vw = text_width(c, value, 60, true);
	set(c, kMuted);
	pico4_text::line(c, "mm", kColX + pad + vw + 12, gy + 46, 80, 28, false);
	// The room for the warning, or the range (or a failure): nothing moves when it shows.
	const double slot_y = gy + 96, slot_h = 104, inner_w = kColW - 2 * pad;
	if (l.warning) {
		const bool hover = f.hover == kLensWarning || f.pressed == kLensWarning;
		fill_box(c, kColX + pad, slot_y, inner_w, slot_h, 16, kWarnBg);
		pico4_overlay::rounded(c, kColX + pad + 0.5, slot_y + 0.5, inner_w - 1, slot_h - 1, 16);
		set(c, hover ? kWarnHeading : kWarnLine);
		cairo_set_line_width(c, hover ? 2 : 1);
		cairo_stroke(c);
		set(c, kWarnText);
		pico4_text::line(c, t.our("lens_close_short"), kColX + pad + 20, slot_y + 12, inner_w - 40, kSmall, false);
		tick_box(c, kColX + pad + 20, slot_y + 54, 34, l.confirmed, kWarnHeading);
		line_mid(c, t.our("lens_closer"), kColX + pad + 68, slot_y + 71, inner_w - 90, kSmall, true, kWarnHeading);
		pico4_hits_add(f.hits, kLensWarning, kColX + pad, slot_y, inner_w, slot_h);
	} else {
		const bool failed = l.message != nullptr;
		set(c, failed ? kBadText : kMuted);
		pico4_text::draw(c, t.our(failed ? l.message : "setup_ipd_range"), kColX + pad, slot_y + 36, inner_w, kSmall, false);
	}
	// −, the slider (the range below 62 mm marked) and +.
	const double ry = slot_y + slot_h + 8, bx1 = kColX + kColW - pad - kButtonH;
	button(c, f, kLensMinus, kColX + pad, ry, kButtonH, "", kSecondary, kMinus);
	button(c, f, kLensPlus, bx1, ry, kButtonH, "", kSecondary, kPlus);
	l.slider_x0 = kColX + pad + kButtonH + 40;
	l.slider_x1 = bx1 - 40;
	const double mid = ry + kButtonH / 2, sw = l.slider_x1 - l.slider_x0;
	fill_box(c, l.slider_x0, mid - 4, sw, 8, 4, kTrack);
	fill_box(c, l.slider_x0, mid + 10, pico4_panel_slider_x(PICO4_PANEL_MM_CLOSE, l.slider_x0, l.slider_x1) - l.slider_x0, 4,
	         2, kOrange);
	if (shown > 0) {
		const double knob = pico4_panel_slider_x(shown, l.slider_x0, l.slider_x1);
		fill_box(c, l.slider_x0, mid - 4, knob - l.slider_x0, 8, 4, kBlue);
		const bool hover = f.hover == kLensSlider || f.pressed == kLensSlider;
		cairo_arc(c, knob, mid, hover ? 23 : 20, 0, 2 * M_PI);
		set(c, kWhite);
		cairo_fill(c);
	}
	pico4_hits_add(f.hits, kLensSlider, l.slider_x0 - 20, ry, sw + 40, kButtonH);
	// The presets, for people taking turns.
	// Tiles of their own height: the page's room below stays free (a longer text has it).
	const double tile_h = 132, py = gy + gh + 24, ph = 58 + tile_h + 22;
	group(c, kColX, py, kColW, ph);
	group_label(c, t.our("lens_people"), kColX + pad, py + 22, inner_w);
	const double tgap = 16, tw = (kColW - 2 * 24 - 3 * tgap) / 4, tile_y = py + 58, text_y = tile_y + 14;
	for (int i = 0; i < PICO4_PANEL_PRESETS; i++) {
		const double tx = kColX + 24 + i * (tw + tgap);
		const int id = kPreset0 + i;
		const bool here = l.presets[i] > 0 && shown > 0 && fabs(l.presets[i] - shown) < 0.15;
		const bool hover = f.hover == id || f.pressed == id;
		fill_box(c, tx, tile_y, tw, tile_h, 18, here ? kSelected : hover ? kButtonHover : kSurface);
		if (hover) {
			hover_ring(c, tx, tile_y, tw, tile_h, 18);
		}
		char number[8];
		snprintf(number, sizeof(number), "%d", i + 1);
		set(c, kMuted);
		pico4_text::draw(c, fill(t.our("lens_preset"), number), tx + 8, text_y + 10, tw - 16, 20, false, pico4_text::kCenter);
		if (l.pressed_preset == i && l.stored) {
			set(c, kGoodText);
			pico4_text::draw(c, t.our("lens_stored"), tx + 8, text_y + 40, tw - 16, 26, true, pico4_text::kCenter);
		} else if (l.presets[i] > 0) {
			snprintf(number, sizeof(number), "%.1f", l.presets[i]);
			set(c, kText);
			pico4_text::draw(c, number, tx + 8, text_y + 38, tw - 16, 30, true, pico4_text::kCenter);
		} else {
			set(c, kMuted);
			pico4_text::draw(c, t.our("lens_hold"), tx + 8, text_y + 44, tw - 16, 20, false, pico4_text::kCenter);
		}
		pico4_hits_add(f.hits, id, tx, tile_y, tw, tile_h);
	}
}

/*!
 * The controllers: each hand's state, and how they connect. Pair only for a hand without a paired
 * controller, as on PICO OS: a listening makes the station forget the one paired (docs/controllers.md),
 * so a paired one away (switched off, battery out) only says how it comes back.
 */
void
draw_controllers(cairo_t *c, const Frame &f, const State &s, const Texts &t)
{
	const Controllers &k = s.ctl;
	topbar(c, f, t.our("controllers_title"), t.our("settings_title"), kBack, kIcons, "");
	const double rh = 112, gy = kContentY;
	group(c, kColX, gy, kColW, 2 * rh);
	for (int hand = 1; hand <= 2; hand++) {
		const bool on = hand == 1 ? k.left : k.right;
		const bool paired = hand == 1 ? k.left_paired : k.right_paired;
		const double ry = gy + (hand - 1) * rh;
		if (hand == 2) {
			row_line(c, kColX + 32, ry, kColW - 64);
		}
		const bool confirming = k.confirm == hand, unpairing = k.unpairing == hand;
		std::string help;
		if (!k.known) {
			help = "\xE2\x80\xA6";
		} else if (unpairing) {
			help.clear(); // the spinner says it
		} else if (confirming) {
			help = t.our("unpair_confirm");
		} else if (on) {
			help.clear(); // the pill says it
		} else if (k.pairing == hand) {
			const double left = std::max(0.0, PICO4_PAIRING_LISTEN_S - (f.now - k.pairing_at));
			help = fill(t.our("pair_listening"), pico4_pair_ui::clock_text((int)std::ceil(left)));
		} else {
			help = t.our(pico4_pairing_may_listen(paired) ? "status_missing" : "status_paired_away");
		}
		chip(c, kController, kColX + 32, ry + 20, 72, on ? kGoodBg : kSurface, on ? kGoodText : kMuted);
		set(c, kText);
		pico4_text::line(c, t.our(hand == 1 ? "controller_left_name" : "controller_right_name"), kColX + 128,
		                 help.empty() ? ry + rh / 2 - kBody * 0.62 : ry + 22, 520, kBody, true);
		const double right = kColX + kColW - 32, by = ry + (rh - kButtonH) / 2;
		// What sits at the row's end, and how wide: the help line takes the rest of the row. Pair for a
		// hand without a paired controller; Unpair for a paired one, connected or away, as PICO OS's
		// controller details offer it, asked again in the row before the station forgets it.
		const std::string pair = t.our("pair"), unpair = t.our("unpair"), cancel = t.our("cancel");
		const std::string connected = t.our("status_connected");
		const bool idle = k.known && k.pairing == 0 && k.unpairing == 0 && k.confirm == 0;
		const bool pairable = idle && pico4_pairing_may_listen(paired);
		const bool unpairable = idle && (on || paired);
		const double bw = text_width(c, pair, kButtonText, true) + 64;
		const double uw = text_width(c, unpair, kButtonText, true) + 64;
		const double cw = text_width(c, cancel, kButtonText, true) + 64;
		const double pw = on ? text_width(c, connected, 20, true) + 2 * 14 + 18 : 0; // pill()'s width
		const double end = unpairing || k.pairing == hand ? 40
		                   : confirming                   ? cw + 16 + uw
		                   : on                           ? pw + (unpairable ? 16 + uw : 0)
		                   : pairable                     ? bw
		                   : unpairable                   ? uw
		                                                  : 0;
		set(c, kMuted);
		pico4_text::line(c, help, kColX + 128, ry + 62, right - (kColX + 128) - (end > 0 ? end + 24 : 0), kSmall, false);
		if (unpairing || k.pairing == hand) {
			spinner(c, right - 20, ry + rh / 2, 16, f.now);
		} else if (confirming) {
			button(c, f, kUnpairConfirm, right - uw, by, uw, unpair, kPrimaryKind);
			button(c, f, kUnpairCancel, right - uw - 16 - cw, by, cw, cancel, kSecondary);
		} else if (on) {
			pill(c, connected, right, ry + rh / 2, kGood, true);
			if (unpairable) {
				button(c, f, hand == 1 ? kUnpairLeft : kUnpairRight, right - pw - 16 - uw, by, uw, unpair, kGhost);
			}
		} else if (pairable) {
			button(c, f, hand == 1 ? kPairLeft : kPairRight, right - bw, by, bw, pair, kSecondary);
		} else if (unpairable) {
			button(c, f, hand == 1 ? kUnpairLeft : kUnpairRight, right - uw, by, uw, unpair, kGhost);
		}
	}
	set(c, kMuted);
	double y = gy + 2 * rh + 28;
	y += pico4_text::draw(c, t.our("controllers_both"), kColX + 8, y, kColW - 16, kSmall, false) + 12;
	if (k.confirm != 0) {
		// What an Unpair means, while its row asks.
		y += pico4_text::draw(c, t.our("unpair_note"), kColX + 8, y, kColW - 16, kSmall, false) + 12;
	}
	if (k.message != nullptr) {
		set(c, kBadText);
		pico4_text::draw(c, t.our(k.message), kColX + 8, y, kColW - 16, kSmall, false);
	}
}

//! The updates: the release as a row with its step's button, its notes in their own group.
void
draw_updates(cairo_t *c, const Frame &f, const State &st, const Texts &t)
{
	const Updates &u = st.up;
	const struct pico4_updates &s = u.status;
	topbar(c, f, t.our("updates_title"), t.our("settings_title"), kBack, kIcons, "");
	const char *action = pico4_updates_action(&s);
	std::string name, help, button_label;
	Icon chip_icon = kDownload;
	Rgb chip_back = kSurface, chip_ink = kText;
	bool round = false, spin = false, moving_bar = false, failed = false;
	const std::string installed = s.installed[0] != '\0' ? fill(t.our("updates_installed"), s.installed) : "";
	switch (s.state) {
	case PICO4_UPDATES_IDLE:
		if (s.current) {
			chip_icon = kCheck, chip_back = kGoodBg, chip_ink = kGoodText;
			name = t.our("updates_current");
			help = installed;
		} else {
			name = installed;
		}
		break;
	case PICO4_UPDATES_CHECKING:
		chip_icon = kRefresh;
		name = t.our("updates_checking");
		moving_bar = true;
		break;
	case PICO4_UPDATES_AVAILABLE:
		round = true, chip_back = kBlueBg, chip_ink = kBlueText;
		name = fill(t.our("updates_available"), s.title[0] != '\0' ? s.title : s.version);
		help = installed;
		break;
	case PICO4_UPDATES_DOWNLOADING: {
		round = true, chip_back = kBlueBg, chip_ink = kBlueText;
		name = fill(t.our("updates_downloading"), s.version);
		const char *part = updates_part(s.part);
		help = part != nullptr ? t.our(part) : "";
		if (s.total > 0) {
			char bytes[48];
			pico4_updates_bytes(s.done, s.total, bytes, sizeof(bytes));
			help += (help.empty() ? "" : ": ") + std::string(bytes);
		}
		break;
	}
	case PICO4_UPDATES_READY:
		chip_icon = kCheck, chip_back = kGoodBg, chip_ink = kGoodText;
		name = fill(t.our("updates_ready"), s.version);
		help = t.our("updates_ready_how");
		break;
	case PICO4_UPDATES_INSTALLING:
		spin = true;
		name = t.our("updates_installing");
		break;
	case PICO4_UPDATES_FAILED:
		chip_icon = kAlert, chip_back = kBadBg, chip_ink = kBadText;
		name = fill(t.our("updates_failed"), s.reason);
		failed = true;
		break;
	default:
		spin = true;
		name = "\xE2\x80\xA6";
		break;
	}
	if (action != nullptr) {
		button_label = t.our(s.state == PICO4_UPDATES_FAILED              ? "updates_retry"
		                     : strcmp(action, "download") == 0            ? "updates_download"
		                     : strcmp(action, "install") == 0             ? "updates_install"
		                                                                  : "updates_check");
	}
	// The row: its height from its words.
	const double pad = 32, chip_s = 72, text_x = kColX + pad + chip_s + 24;
	const double bw = button_label.empty() ? 0 : text_width(c, button_label, kButtonText, true) + 64;
	const double text_w = kColX + kColW - pad - (bw > 0 ? bw + 24 : 0) - text_x;
	const double name_h = pico4_text::draw(c, name, text_x, 0, text_w, kBody, true, pico4_text::kStart, true);
	const double help_h = help.empty() ? 0 : pico4_text::draw(c, help, text_x, 0, text_w, kSmall, false, pico4_text::kStart, true);
	const bool bar_shown = moving_bar || s.state == PICO4_UPDATES_DOWNLOADING;
	const double inner = name_h + (bar_shown ? 30 : 0) + (help_h > 0 ? help_h + 6 : 0);
	const double rh = std::max(136.0, inner + 48), gy = kContentY;
	group(c, kColX, gy, kColW, rh);
	const double cy = gy + rh / 2;
	if (spin) {
		spinner(c, kColX + pad + chip_s / 2, cy, 18, f.now);
	} else {
		chip(c, chip_icon, kColX + pad, cy - chip_s / 2, chip_s, chip_back, chip_ink, round);
	}
	double ty = cy - inner / 2;
	set(c, failed ? kBadText : kText);
	pico4_text::draw(c, name, text_x, ty, text_w, kBody, true);
	ty += name_h;
	if (bar_shown) {
		bar(c, text_x, ty + 12, text_w, moving_bar || s.total <= 0 ? -1 : pico4_updates_fraction(&s), f.now);
		ty += 30;
	}
	if (help_h > 0) {
		set(c, kMuted);
		pico4_text::draw(c, help, text_x, ty + 6, text_w, kSmall, false);
	}
	if (bw > 0) {
		const bool main = strcmp(action, "download") == 0 || strcmp(action, "install") == 0;
		button(c, f, kUpdateAction, kColX + kColW - pad - bw, cy - kButtonH / 2, bw, button_label,
		       main && !failed ? kPrimaryKind : kSecondary);
	}
	double y = gy + rh + 24;
	// The release's notes, and that the download goes on without the dashboard.
	if (s.state == PICO4_UPDATES_DOWNLOADING) {
		set(c, kMuted);
		y += pico4_text::draw(c, t.our("updates_background"), kColX + 8, y, kColW - 16, kSmall, false) + 16;
	} else if (s.notes[0] != '\0' && (s.state == PICO4_UPDATES_AVAILABLE || s.state == PICO4_UPDATES_READY)) {
		const double nh = std::min(f.h - 24 - y, 58 + pico4_text::draw(c, s.notes, 0, 0, kColW - 2 * pad, kSmall, false,
		                                                            pico4_text::kStart, true) + 24);
		group(c, kColX, y, kColW, nh);
		group_label(c, t.our("updates_whats_new"), kColX + pad, y + 22, kColW - 2 * pad);
		cairo_save(c);
		cairo_rectangle(c, kColX, y + 50, kColW, nh - 60);
		cairo_clip(c);
		set(c, kText);
		pico4_text::draw(c, s.notes, kColX + pad, y + 58, kColW - 2 * pad, kSmall, false);
		cairo_restore(c);
		y += nh + 16;
	}
	if (u.message != nullptr) {
		set(c, kBadText);
		pico4_text::draw(c, t.our(u.message), kColX + 8, y, kColW - 16, kSmall, false);
	}
}

//! About: the headset, then every part's version, scrolled by the thumbstick.
void
draw_about(cairo_t *c, const Frame &f, State &s, const Texts &t)
{
	const About &a = s.about;
	topbar(c, f, t.our("about_title"), t.our("settings_title"), kBack, kStickV, t.our("thumb_scroll"));
	const double art = 88, hy = kContentY;
	headset_art(c, kColX, hy, art);
	set(c, kText);
	pico4_text::line(c, "PICO 4", kColX + art + 24, hy + 8, 600, 34, true);
	set(c, kMuted);
	pico4_text::line(c, "overpressure  \xC2\xB7  " + flavour_name(a.flavour), kColX + art + 24, hy + 52, 600, kSmall, false);
	const std::string none = "\xE2\x80\x94";
	auto or_none = [&](const std::string &v) { return v.empty() ? none : v; };
	const struct
	{
		std::string label, value, note;
	} rows[] = {
	    {t.our("about_system"), or_none(a.release), a.commit},
	    {"overpressure", or_none(a.overpressure), ""},
	    {t.our("about_recovery"), or_none(a.recovery), ""},
	    {t.our("about_packages"), or_none(a.packages), ""},
	    {t.our("about_kernel"), or_none(a.kernel), a.linux_release},
	    {"SteamVR", or_none(a.steamvr), ""},
	    {"Mesa", or_none(a.mesa), ""},
	    {t.our("about_driver"), or_none(a.driver), "pico4-monado"},
	};
	const int count = (int)(sizeof(rows) / sizeof(rows[0]));
	s.about.first = pico4_list_scroll(s.about.first, 0, kAboutRows, count);
	const double gy = hy + art + 24, rh = 72, list_y = gy + 56, pad = 32;
	group(c, kColX, gy, kColW, 56 + kAboutRows * rh + 12);
	group_label(c, t.our("about_versions"), kColX + pad, gy + 22, kColW - 2 * pad);
	cairo_save(c);
	cairo_rectangle(c, kColX, list_y, kColW, kAboutRows * rh);
	cairo_clip(c);
	for (int r = 0; r < kAboutRows && s.about.first + r < count; r++) {
		const auto &row = rows[s.about.first + r];
		const double ry = list_y + r * rh;
		if (r > 0) {
			row_line(c, kColX + pad, ry, kColW - 2 * pad);
		}
		// The value at the right in a fixed-width face; what it is beside it, muted. Measured and
		// drawn the right way round on a mirrored page, where it sits on the left.
		cairo_save(c);
		pico4_text::unmirror(c, 0, 0);
		PangoLayout *layout = pango_cairo_create_layout(c);
		PangoFontDescription *font = pango_font_description_from_string("Adwaita Mono, DejaVu Sans Mono, monospace");
		pango_font_description_set_absolute_size(font, 23 * PANGO_SCALE);
		pango_font_description_set_weight(font, PANGO_WEIGHT_SEMIBOLD);
		pango_layout_set_font_description(layout, font);
		pango_layout_set_text(layout, row.value.c_str(), -1);
		int vw, vh;
		pango_layout_get_pixel_size(layout, &vw, &vh);
		cairo_restore(c);
		const double vx = kColX + kColW - pad - 16 - vw;
		set(c, kText);
		cairo_save(c);
		pico4_text::unmirror(c, vx, vw);
		pango_cairo_update_layout(c, layout);
		cairo_move_to(c, vx, ry + (rh - vh) / 2);
		pango_cairo_show_layout(c, layout);
		pico4_text::note(c, layout, vx, ry + (rh - vh) / 2, row.value);
		cairo_restore(c);
		pango_font_description_free(font);
		g_object_unref(layout);
		// The label takes what it needs of the room left of the value, at least 320 px; the note what
		// is left between them.
		const double lx = kColX + pad, room = vx - 20 - lx;
		const double note_w = row.note.empty() ? 0 : text_width(c, row.note, 18, false);
		const double lw = std::min(room, std::max(std::min(320.0, room),
		                                          std::min(text_width(c, row.label, kBody, false) + 2,
		                                                   room - (note_w > 0 ? note_w + 24 : 0))));
		line_mid(c, row.label, lx, ry + rh / 2, lw, kBody, false, kText);
		if (note_w > 0) {
			const double nw = std::min(note_w, vx - 20 - (lx + lw + 24));
			if (nw > 40) {
				set(c, kMuted);
				pico4_text::line(c, row.note, vx - 20 - nw, ry + rh / 2 - 12, nw + 2, 18, false);
			}
		}
	}
	cairo_restore(c);
	scroll_track(c, kColX + kColW - 14, list_y + 4, kAboutRows * rh - 8, s.about.first, kAboutRows, count);
}

void
draw_tab(cairo_surface_t *surface, State &s, const Texts &t, double now)
{
	cairo_t *c = cairo_create(surface);
	pico4_hits_clear(&s.hits);
	Frame f{PICO4_SETTINGS_W, PICO4_SETTINGS_H, &s.hits, s.hover, s.pressed, now};
	background(c, f, t.rtl());
	switch (s.page) {
	case PICO4_SETTINGS_LENSES: draw_lenses(c, f, s, t); break;
	case PICO4_SETTINGS_CONTROLLERS: draw_controllers(c, f, s, t); break;
	case PICO4_SETTINGS_UPDATES: draw_updates(c, f, s, t); break;
	case PICO4_SETTINGS_ABOUT: draw_about(c, f, s, t); break;
	default: draw_home(c, f, s, t); break;
	}
	cairo_destroy(c);
	cairo_surface_flush(surface);
}

//! The pairing in front of the wearer, as the setup's first step, with Close.
void
draw_front(cairo_surface_t *surface, State &s, const Texts &t, double now)
{
	cairo_t *c = cairo_create(surface);
	pico4_hits_clear(&s.front_hits);
	Frame f{PICO4_FRONT_W, PICO4_FRONT_H, &s.front_hits, s.front_hover, s.front_pressed, now};
	background(c, f, t.rtl());
	pico4_pair_ui::Pairing p;
	p.known = s.ctl.known;
	p.left = s.ctl.left;
	p.right = s.ctl.right;
	p.pairing = s.ctl.pairing;
	p.listen_left = std::max(0.0, PICO4_PAIRING_LISTEN_S - (now - s.ctl.pairing_at));
	p.message = s.ctl.message != nullptr ? t.our(s.ctl.message) : "";
	const double pills = pico4_pair_ui::hand_pills(c, f, t, p);
	topbar(c, f, t.our("controllers_title"), "", PICO4_HIT_NONE, kIcons, "", -1, pills + 24);
	pico4_pair_ui::content(c, f, t, p, true, false);
	footer(c, f);
	const std::string close = t.our("close");
	const double bw = text_width(c, close, kButtonText, true) + 64;
	button(c, f, kFrontClose, f.w - kSide - bw, footer_y(f), bw, close, kSecondary);
	cairo_destroy(c);
	cairo_surface_flush(surface);
}

//! A notice in front of the wearer, as PICO OS's: a controller's icon and one short text.
void
draw_notice(cairo_surface_t *surface, const char *key, const Texts &t)
{
	cairo_t *c = cairo_create(surface);
	struct pico4_hits none;
	pico4_hits_clear(&none);
	Frame f{PICO4_NOTICE_W, PICO4_NOTICE_H, &none, PICO4_HIT_NONE, PICO4_HIT_NONE, 0};
	background(c, f, t.rtl());
	const double chip_size = 96, x = 40 + chip_size + 32, w = f.w - x - 40;
	chip(c, kController, 40, (f.h - chip_size) / 2, chip_size, kSurface, kBlue, true);
	const std::string text = t.our(key);
	const double size = 30, h = pico4_text::draw(c, text, x, 0, w, size, false, pico4_text::kStart, true);
	set(c, kText);
	pico4_text::draw(c, text, x, (f.h - h) / 2, w, size, false);
	cairo_destroy(c);
	cairo_surface_flush(surface);
}

//! A notice's text key.
const char *
notice_key(enum pico4_notice n)
{
	switch (n) {
	case PICO4_NOTICE_LEFT_GONE: return "notice_left_gone";
	case PICO4_NOTICE_RIGHT_GONE: return "notice_right_gone";
	case PICO4_NOTICE_ALL_GONE: return "notice_all_gone";
	case PICO4_NOTICE_UNPAIRED: return "notice_unpaired";
	default: return nullptr;
	}
}

//! The tab's icon: the lens distance's chip on the panel's background.
void
draw_thumbnail(cairo_surface_t *surface)
{
	cairo_t *c = cairo_create(surface);
	set(c, kBg);
	cairo_paint(c);
	chip(c, kLenses, 48, 48, 160, kSurface, kBlue);
	cairo_destroy(c);
	cairo_surface_flush(surface);
}

// -- Rendering without SteamVR --------------------------------------------------------------------------

//! @p text into the status field @p field, cut to its size.
template <size_t N>
void
put(char (&field)[N], const char *text)
{
	snprintf(field, N, "%s", text);
}

int
render(const char *dir, const char *language)
{
	Texts t;
	t.load(language != nullptr ? language : "english");
	int r = 0;
	cairo_surface_t *tab = cairo_image_surface_create(CAIRO_FORMAT_ARGB32, PICO4_SETTINGS_W, PICO4_SETTINGS_H);
	cairo_surface_t *front = cairo_image_surface_create(CAIRO_FORMAT_ARGB32, PICO4_FRONT_W, PICO4_FRONT_H);
	auto save = [&](cairo_surface_t *surface, const char *name) {
		const std::string file = std::string(dir) + "/" + name + ".png";
		r |= cairo_surface_write_to_png(surface, file.c_str()) != CAIRO_STATUS_SUCCESS;
		r |= pico4_text::overlaps(name) > 0;
	};
	pico4_text::recording() = true;
	State s;
	s.about = {"2026.12.0b1", "2026.12.0b0-13-g8b9e107", "2026.12.0b1", "steamos", "2026.12.0b1", "2026.12.1",
	           "phoenix/7.2-11", "7.2.0-phoenix", "2.9.4-1", "26.1.6-1", "25.1.0-23", 0};
	s.lens.mm = 64.0;
	s.lens.presets[0] = 63.5;
	s.lens.presets[1] = 64.0;
	s.ctl.known = true;
	s.ctl.left = true;
	struct pico4_updates &u = s.up.status;
	u.state = PICO4_UPDATES_AVAILABLE;
	put(u.installed, "2026.12.0b1");
	put(u.version, "2026.12.0b2");
	put(u.title, "PICO 4 2026.12.0 beta 2");
	put(u.notes, "Updates from Overpressure Settings, over the headset's own network\nThe recovery installs a signed update "
	             "without a computer\nThe setup starts with the controllers and the lenses");
	s.page = PICO4_SETTINGS_HOME;
	s.hover = kTileLenses;
	draw_tab(tab, s, t, 0);
	save(tab, "settings-home");
	s.hover = PICO4_HIT_NONE;
	s.page = PICO4_SETTINGS_LENSES;
	draw_tab(tab, s, t, 0);
	save(tab, "settings-lenses");
	s.lens.mm = 62.0;
	s.lens.warning = true;
	draw_tab(tab, s, t, 0);
	save(tab, "settings-lenses-close");
	s.lens.confirmed = true;
	s.lens.mm = 60.5;
	draw_tab(tab, s, t, 0);
	save(tab, "settings-lenses-close-ticked");
	s.lens = Lenses();
	s.lens.mm = 64.0;
	s.page = PICO4_SETTINGS_CONTROLLERS;
	draw_tab(tab, s, t, 0);
	save(tab, "settings-controllers");
	s.ctl.pairing = 2;
	draw_tab(tab, s, t, 0.4);
	save(tab, "settings-controllers-pairing");
	s.ctl.pairing = 0;
	{
		// The left paired but away (no Pair), the right not paired (Pair).
		const Controllers was = s.ctl;
		s.ctl.left = s.ctl.right = s.ctl.right_paired = false;
		s.ctl.left_paired = true;
		draw_tab(tab, s, t, 0);
		save(tab, "settings-controllers-paired-away");
		s.ctl.left = true;
		s.ctl.right = s.ctl.right_paired = false;
		s.ctl.confirm = 1;
		draw_tab(tab, s, t, 0);
		save(tab, "settings-controllers-unpair-confirm");
		s.ctl = was;
	}
	s.page = PICO4_SETTINGS_UPDATES;
	draw_tab(tab, s, t, 0);
	save(tab, "settings-updates-available");
	u.state = PICO4_UPDATES_CHECKING;
	draw_tab(tab, s, t, 0.3);
	save(tab, "settings-updates-checking");
	u.state = PICO4_UPDATES_DOWNLOADING;
	put(u.part, "packages");
	u.done = 1200ll << 20;
	u.total = 2900ll << 20;
	draw_tab(tab, s, t, 0);
	save(tab, "settings-updates-downloading");
	u.state = PICO4_UPDATES_READY;
	draw_tab(tab, s, t, 0);
	save(tab, "settings-updates-ready");
	u.state = PICO4_UPDATES_FAILED;
	put(u.step, "install");
	put(u.reason, "the battery is below 40 %: charge the headset or plug it in, then try again");
	draw_tab(tab, s, t, 0);
	save(tab, "settings-updates-failed");
	u.state = PICO4_UPDATES_IDLE;
	u.current = true;
	put(u.installed, "2026.12.0b2");
	draw_tab(tab, s, t, 0);
	save(tab, "settings-updates-current");
	s.page = PICO4_SETTINGS_ABOUT;
	draw_tab(tab, s, t, 0);
	save(tab, "settings-about");
	s.about.first = 4;
	draw_tab(tab, s, t, 0);
	save(tab, "settings-about-scrolled");
	s.ctl.left = false;
	s.ctl.pairing = 1;
	s.ctl.pairing_at = -21;
	draw_front(front, s, t, 0.5);
	save(front, "settings-front-pairing");
	s.ctl.left = true;
	s.ctl.pairing = 2;
	draw_front(front, s, t, 0.5);
	save(front, "settings-front-pairing-right");
	cairo_surface_t *notice = cairo_image_surface_create(CAIRO_FORMAT_ARGB32, PICO4_NOTICE_W, PICO4_NOTICE_H);
	for (const char *key : {"notice_left_gone", "notice_all_gone", "notice_unpaired", "notice_battery_right"}) {
		draw_notice(notice, key, t);
		save(notice, (std::string("settings-") + key).c_str());
	}
	cairo_surface_destroy(notice);
	cairo_surface_destroy(tab);
	cairo_surface_destroy(front);
	return r;
}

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

	Vr vrs;
	const int opened = vr_open("overpressure-settings", vrs, &g_stop);
	if (opened != 0) {
		return opened == 2 ? 0 : 1;
	}
	vr::IVROverlay *overlay = vrs.overlay;
	vr::IVRSystem *system = vrs.system;

	Texts texts;
	std::string language = "english";
	{
		char lang[32];
		const std::string vdf = registry();
		if (pico4_setup_registry_language(vdf.c_str(), lang, sizeof(lang))) {
			language = lang;
		}
		texts.load(language);
	}
	vr::VROverlayHandle_t tab, thumbnail, front, notice;
	if (overlay->CreateDashboardOverlay("overpressure.settings", texts.our("settings_title").c_str(), &tab, &thumbnail) !=
	        vr::VROverlayError_None ||
	    overlay->CreateOverlay("overpressure.settings.controllers", "Overpressure controllers", &front) != vr::VROverlayError_None ||
	    overlay->CreateOverlay("overpressure.settings.notice", "Overpressure notice", &notice) != vr::VROverlayError_None) {
		fprintf(stderr, "overpressure-settings: no overlays\n");
		return 1;
	}
	const vr::HmdVector2_t tab_scale = {{(float)PICO4_SETTINGS_W, (float)PICO4_SETTINGS_H}};
	const vr::HmdVector2_t front_scale = {{(float)PICO4_FRONT_W, (float)PICO4_FRONT_H}};
	overlay->SetOverlayWidthInMeters(tab, PICO4_SETTINGS_M);
	overlay->SetOverlayInputMethod(tab, vr::VROverlayInputMethod_Mouse);
	overlay->SetOverlayMouseScale(tab, &tab_scale);
	// The thumbstick: up and down scroll a list, left and right move the lenses. Smooth scrolling, as
	// gamescope's windows take it: SteamVR's discrete events never reached these panels.
	overlay->SetOverlayFlag(tab, vr::VROverlayFlags_SendVRSmoothScrollEvents, true);
	overlay->SetOverlayWidthInMeters(front, PICO4_FRONT_M);
	overlay->SetOverlayInputMethod(front, vr::VROverlayInputMethod_Mouse);
	overlay->SetOverlayMouseScale(front, &front_scale);
	// The laser reaches the panel outside the dashboard too, and it is drawn over Steam's window.
	overlay->SetOverlayFlag(front, vr::VROverlayFlags_MakeOverlaysInteractiveIfVisible, true);
	overlay->SetOverlaySortOrder(front, 100);
	// The notice: in front of the eyes and every panel, over all of them, it moves with the head while it shows.
	overlay->SetOverlayWidthInMeters(notice, PICO4_NOTICE_M);
	overlay->SetOverlaySortOrder(notice, 101);
	{
		vr::HmdMatrix34_t m = {{{1, 0, 0, 0}, {0, 1, 0, -PICO4_NOTICE_BELOW_M}, {0, 0, 1, -PICO4_NOTICE_DISTANCE_M}}};
		overlay->SetOverlayTransformTrackedDeviceRelative(notice, vr::k_unTrackedDeviceIndex_Hmd, &m);
	}

	cairo_surface_t *tab_surface = cairo_image_surface_create(CAIRO_FORMAT_ARGB32, PICO4_SETTINGS_W, PICO4_SETTINGS_H);
	cairo_surface_t *front_surface = cairo_image_surface_create(CAIRO_FORMAT_ARGB32, PICO4_FRONT_W, PICO4_FRONT_H);
	cairo_surface_t *notice_surface = cairo_image_surface_create(CAIRO_FORMAT_ARGB32, PICO4_NOTICE_W, PICO4_NOTICE_H);
	Gpu gpu;
	Texture tab_texture, front_texture, thumbnail_texture, notice_texture;
	if (!gpu_create(gpu, vrs.compositor, "overpressure-settings") || !texture_create(gpu, thumbnail_texture, 256, 256) ||
	    !texture_create(gpu, tab_texture, PICO4_SETTINGS_W, PICO4_SETTINGS_H) ||
	    !texture_create(gpu, front_texture, PICO4_FRONT_W, PICO4_FRONT_H) ||
	    !texture_create(gpu, notice_texture, PICO4_NOTICE_W, PICO4_NOTICE_H)) {
		fprintf(stderr, "overpressure-settings: no Vulkan textures\n");
		return 1;
	}
	{
		cairo_surface_t *small = cairo_image_surface_create(CAIRO_FORMAT_ARGB32, 256, 256);
		draw_thumbnail(small);
		if (!texture_show(gpu, thumbnail_texture, small, overlay, thumbnail)) {
			fprintf(stderr, "overpressure-settings: thumbnail not accepted\n");
		}
		cairo_surface_destroy(small);
	}
	printf("overpressure-settings: in the dashboard\n");
	fflush(stdout);

	State s;
	pico4_hits_clear(&s.hits);
	pico4_hits_clear(&s.front_hits);
	Lenses &l = s.lens;
	Controllers &k = s.ctl;
	Updates &up = s.up;
	read_about(s.about, false);
	const std::string path = presets_path();
	pico4_panel_presets_load(path.c_str(), l.presets);
	Front placement;
	Request status, pair, unpair;
	Child dashboard_off; //!< pico4-steamvr-switch closing SteamVR's dashboard for the panel in front
	bool front_shown = false;
	Notice shown_notice;
	//! Show the notice @p key (a text key) for PICO4_NOTICE_S, in place of one showing.
	auto show_notice = [&](const char *key, double now) {
		draw_notice(notice_surface, key, texts);
		if (!texture_show(gpu, notice_texture, notice_surface, overlay, notice)) {
			fprintf(stderr, "overpressure-settings: image not accepted\n");
			return;
		}
		overlay->ShowOverlay(notice);
		shown_notice = {key, now};
		printf("overpressure-settings: notice %s\n", key);
		fflush(stdout);
	};
	bool setup_pending = true; //!< the first-run setup still to come or running: it pairs itself
	// The controllers' time to reconnect by themselves runs from the start and again from each wake:
	// the driver powers their radio off while the system sleeps (pico4_hmd.c).
	double reconnect_from = now_s(), slept = slept_s();
	double next_read = 0, next_status = 0, next_registry = 0, both_since = 0;
	bool tab_dirty = true, front_dirty = false, drawn = false, running = true;
	bool status_fresh = false; //!< a status answered since the last pairing: the rescue waits for it
	size_t pair_told = 0;      //!< the pairing's answers taken so far
	float scroll_x = 0, scroll_y = 0; //!< the thumbstick's scrolling, short of a step
	bool scroll_seen = false;

	auto start_pairing = [&](int hand, bool hands_free) {
		char text[32];
		snprintf(text, sizeof(text), "pair %s %d", hand == 1 ? "left" : "right", PICO4_PAIRING_LISTEN_S);
		k.hands_free = hands_free;
		if (pair.start(text)) {
			k.pairing = hand;
			k.pairing_at = now_s();
			k.message = nullptr;
			pair_told = 0;
			status_fresh = false;
		} else {
			k.message = "controller_radio";
		}
		tab_dirty = front_dirty = true;
	};
	auto show_front = [&](bool on) {
		if (on && !front_shown) {
			placement.place(overlay, system, front);
			overlay->ShowOverlay(front);
			printf("overpressure-settings: the controllers in front of the wearer\n");
			fflush(stdout);
		} else if (!on && front_shown) {
			overlay->HideOverlay(front);
		}
		front_shown = on;
		both_since = 0;
		front_dirty = on;
	};
	auto open_page = [&](enum pico4_settings_page page) {
		s.page = page;
		s.hover = s.pressed = PICO4_HIT_NONE;
		if (page == PICO4_SETTINGS_ABOUT) {
			read_about(s.about, true);
			s.about.first = 0;
		}
		up.next = 0;
		tab_dirty = true;
	};
	//! What a control does once let go on.
	auto act = [&](int id) {
		switch (id) {
		case kBack: open_page(PICO4_SETTINGS_HOME); break;
		case kTileLenses: open_page(PICO4_SETTINGS_LENSES); break;
		case kTileControllers: open_page(PICO4_SETTINGS_CONTROLLERS); break;
		case kTileUpdates:
		case kHeaderUpdate: open_page(PICO4_SETTINGS_UPDATES); break;
		case kTileAbout: open_page(PICO4_SETTINGS_ABOUT); break;
		case kLensMinus:
		case kLensPlus:
			if (shown_mm(l) > 0) {
				request_move(l, shown_mm(l), shown_mm(l) + (id == kLensPlus ? 1 : -1) * PICO4_PANEL_STEP_MM);
			}
			break;
		case kLensWarning: l.confirmed = !l.confirmed; break;
		case kUnpairLeft:
		case kUnpairRight:
			k.confirm = id == kUnpairLeft ? 1 : 2;
			k.message = nullptr;
			break;
		case kUnpairCancel: k.confirm = 0; break;
		case kUnpairConfirm:
			// Sent once no other request holds the driver's socket (the loop).
			k.unpairing = k.confirm;
			k.confirm = 0;
			break;
		case kPairLeft:
		case kPairRight:
			// Only shown for a hand without a paired controller; the status may have changed since.
			if (pico4_pairing_may_listen(id == kPairLeft ? k.left_paired : k.right_paired)) {
				start_pairing(id == kPairLeft ? 1 : 2, false);
			}
			break;
		case kUpdateAction: {
			const char *step = pico4_updates_action(&up.status);
			if (step != nullptr && !up.starter.active()) {
				start_step(up, step);
			}
			break;
		}
		default:
			if (id >= kPreset0 && id < kPreset0 + PICO4_PANEL_PRESETS && !l.stored && l.presets[id - kPreset0] > 0 &&
			    shown_mm(l) > 0) {
				request_move(l, shown_mm(l), l.presets[id - kPreset0]);
			}
			break;
		}
		tab_dirty = true;
	};

	while (running && !g_stop) {
		const double now = now_s();
		if (const double sl = slept_s(); sl > slept + kWokeS) {
			reconnect_from = now;
			slept = sl;
		}
		vr::VREvent_t e;
		while (overlay->PollNextOverlayEvent(tab, &e, sizeof(e))) {
			const double x = mirror_x(e.data.mouse.x, PICO4_SETTINGS_W, texts.rtl());
			const double y = PICO4_SETTINGS_H - e.data.mouse.y; // SteamVR's y points up
			switch (e.eventType) {
			case vr::VREvent_MouseMove: {
				const int at = pico4_hits_at(&s.hits, x, y);
				if (at != s.hover) {
					s.hover = at;
					tab_dirty = true;
				}
				// The slider follows the laser while held; the knob stops at 62 mm with the warning.
				if (s.pressed == kLensSlider && l.drag_from > 0) {
					bool refused;
					l.target = pico4_panel_gate(l.drag_from, pico4_panel_slider_mm(x, l.slider_x0, l.slider_x1), l.confirmed, &refused);
					l.warning = pico4_panel_warning_after(l.warning, refused, l.target);
					tab_dirty = true;
				}
				break;
			}
			case vr::VREvent_FocusLeave:
				s.hover = PICO4_HIT_NONE;
				scroll_x = scroll_y = 0;
				tab_dirty = true;
				break;
			case vr::VREvent_MouseButtonDown:
				s.pressed = s.hover = pico4_hits_at(&s.hits, x, y);
				if (s.pressed >= kPreset0 && s.pressed < kPreset0 + PICO4_PANEL_PRESETS) {
					l.pressed_preset = s.pressed - kPreset0;
					l.pressed_at = now;
					l.stored = false;
				}
				if (s.pressed == kLensSlider && l.mm > 0) {
					l.drag_from = shown_mm(l);
					bool refused;
					l.target = pico4_panel_gate(l.drag_from, pico4_panel_slider_mm(x, l.slider_x0, l.slider_x1), l.confirmed, &refused);
					l.warning = pico4_panel_warning_after(l.warning, refused, l.target);
				}
				tab_dirty = true;
				break;
			case vr::VREvent_MouseButtonUp: {
				const int was = s.pressed;
				s.pressed = PICO4_HIT_NONE;
				if (was == kLensSlider) {
					const double from = l.drag_from;
					l.drag_from = 0;
					if (from > 0 && fabs(l.target - from) >= 0.01) {
						start_move(l, l.target);
					}
				} else if (was != PICO4_HIT_NONE && was == pico4_hits_at(&s.hits, x, y)) {
					act(was);
				}
				l.pressed_preset = -1;
				l.stored = false;
				tab_dirty = true;
				break;
			}
			case vr::VREvent_ScrollSmooth: {
				// Up and down scroll the About list, left and right move the lenses (positive: up, left).
				const float dx = e.data.scroll.xdelta, dy = e.data.scroll.ydelta;
				if (!scroll_seen) {
					scroll_seen = true;
					printf("overpressure-settings: the thumbstick scrolls (%.2f, %.2f)\n", dx, dy);
					fflush(stdout);
				}
				const bool across = fabsf(dx) > fabsf(dy);
				const int down = across ? 0 : -pico4_scroll_steps(&scroll_y, dy);
				// The knob follows the stick, on a mirrored page (its distance growing to the left) too.
				const int wider = across ? (texts.rtl() ? 1 : -1) * pico4_scroll_steps(&scroll_x, dx) : 0;
				if (s.page == PICO4_SETTINGS_ABOUT && down != 0) {
					s.about.first = pico4_list_scroll(s.about.first, down, kAboutRows, 8);
					tab_dirty = true;
				} else if (s.page == PICO4_SETTINGS_LENSES && wider != 0 && shown_mm(l) > 0) {
					request_move(l, shown_mm(l), shown_mm(l) + wider * PICO4_PANEL_STEP_MM);
					tab_dirty = true;
				}
				break;
			}
			default: break;
			}
		}
		while (overlay->PollNextOverlayEvent(front, &e, sizeof(e))) {
			const double x = mirror_x(e.data.mouse.x, PICO4_FRONT_W, texts.rtl());
			const double y = PICO4_FRONT_H - e.data.mouse.y;
			if (e.eventType == vr::VREvent_MouseMove) {
				const int at = pico4_hits_at(&s.front_hits, x, y);
				front_dirty = front_dirty || at != s.front_hover;
				s.front_hover = at;
			} else if (e.eventType == vr::VREvent_FocusLeave) {
				s.front_hover = PICO4_HIT_NONE;
				front_dirty = true;
			} else if (e.eventType == vr::VREvent_MouseButtonDown) {
				s.front_pressed = pico4_hits_at(&s.front_hits, x, y);
				front_dirty = true;
			} else if (e.eventType == vr::VREvent_MouseButtonUp) {
				const int was = s.front_pressed;
				s.front_pressed = PICO4_HIT_NONE;
				if (was == kFrontClose && was == pico4_hits_at(&s.front_hits, x, y)) {
					show_front(false);
				}
				front_dirty = true;
			}
		}
		while (system->PollNextEvent(&e, sizeof(e))) {
			if (e.eventType == vr::VREvent_Quit) {
				system->AcknowledgeQuit_Exiting();
				running = false;
			} else if (e.eventType == vr::VREvent_TrackedDeviceUserInteractionStarted &&
			           e.trackedDeviceIndex == vr::k_unTrackedDeviceIndex_Hmd && front_shown) {
				// Put on (the wear sensor): the panel came up wherever the headset lay; in front again.
				placement.place(overlay, system, front);
			}
		}
		const bool visible = overlay->IsOverlayVisible(tab);
		// Leaving the lens page clears the warning's box, as PICO OS does when its panel closes.
		if ((!visible || s.page != PICO4_SETTINGS_LENSES) && (l.warning || l.confirmed)) {
			l.warning = l.confirmed = false;
			tab_dirty = true;
		}
		if (!visible && s.hover != PICO4_HIT_NONE) {
			s.hover = s.pressed = PICO4_HIT_NONE;
		}

		// The lenses: a held preset stores the distance, a finished move, the driver's distance.
		if (l.pressed_preset >= 0 && !l.stored && now - l.pressed_at >= PICO4_PANEL_HOLD_S && l.mm > 0) {
			l.presets[l.pressed_preset] = round(l.mm * 10) / 10;
			l.stored = true;
			if (!pico4_panel_presets_save(path.c_str(), l.presets)) {
				l.message = "lens_store_failed";
			}
			tab_dirty = true;
		}
		tab_dirty = reap_mover(l) || tab_dirty;
		if (now >= next_read) {
			next_read = now + (visible ? 0.25 : 2.0);
			vr::ETrackedPropertyError pe;
			const float m = system->GetFloatTrackedDeviceProperty(vr::k_unTrackedDeviceIndex_Hmd, vr::Prop_UserIpdMeters_Float, &pe);
			if (pe == vr::TrackedProp_Success && m > 0.05f && fabs(m * 1000 - l.mm) >= 0.05) {
				l.mm = m * 1000;
				tab_dirty = true;
			}
			// The driver has caught up with the finished move.
			if (l.mover <= 0 && s.pressed != kLensSlider && l.target > 0 && now - l.pressed_at > 2.5) {
				l.target = 0;
				tab_dirty = true;
			}
		}

		// Steam's language and the setup's state, from the client's registry and the setup's mark.
		if (now >= next_registry) {
			next_registry = now + 5;
			const std::string vdf = registry();
			setup_pending = pico4_setup_starts(pico4_pairing_oobe_done(vdf.c_str()), mark_exists("setup-done"));
			char lang[32];
			const std::string now_language = pico4_setup_registry_language(vdf.c_str(), lang, sizeof(lang)) ? lang : language;
			if (now_language != language || !texts.steam_found) {
				language = now_language;
				texts.load(language);
				overlay->SetOverlayName(tab, texts.our("settings_title").c_str());
				tab_dirty = front_dirty = true;
			}
		}

		// An unpair the row confirmed, once no other request holds the driver's socket.
		if (k.unpairing != 0 && !unpair.active() && !unpair.done && !pair.active() && !status.active()) {
			const char *hand = k.unpairing == 1 ? "left" : "right";
			if (unpair.start(std::string("unpair ") + hand)) {
				printf("overpressure-settings: unpairing the %s controller\n", hand);
				fflush(stdout);
			} else {
				k.unpairing = 0;
				k.message = "controller_radio";
				tab_dirty = true;
			}
		}
		if (unpair.poll() && unpair.done) {
			const bool ok = !unpair.answers.empty() && pico4_pairing_unpaired(unpair.answers.back().c_str());
			printf("overpressure-settings: %s\n", unpair.answers.empty() ? "unpair: no answer" : unpair.answers.back().c_str());
			fflush(stdout);
			if (!ok) {
				k.message = "controller_unpair_failed";
			}
			k.unpairing = 0;
			unpair.done = false;
			unpair.answers.clear();
			next_status = 0; // the new state, now
			tab_dirty = true;
		}
		// The controllers' state from the driver, while no pairing holds its socket; during the setup
		// only while the tab shows (the setup asks it itself).
		if (!pair.active() && !status.active() && !unpair.active() && now >= next_status && (!setup_pending || visible)) {
			next_status = now + 2;
			status.start("status");
		}
		if (status.poll() && status.done) {
			bool left, right, left_paired, right_paired;
			if (!status.answers.empty() && pico4_pairing_parse_status(status.answers[0].c_str(), &left, &right,
			                                                          &left_paired, &right_paired)) {
				if (!k.known || left != k.left || right != k.right) {
					tab_dirty = front_dirty = true;
				}
				// A controller gone, as PICO OS tells it: not while the setup pairs, and not for the
				// controllers' radio having slept with the system (they reconnect by themselves then).
				const enum pico4_notice n =
				    k.known ? pico4_settings_notice(k.left, k.right, k.left_paired, k.right_paired, left, right,
				                                    left_paired, right_paired)
				            : PICO4_NOTICE_NONE;
				if (n != PICO4_NOTICE_NONE && !setup_pending &&
				    (n == PICO4_NOTICE_UNPAIRED || now - reconnect_from >= PICO4_PAIRING_WAIT_S)) {
					show_notice(notice_key(n), now);
				}
				k.known = true;
				k.left = left;
				k.right = right;
				k.left_paired = left_paired;
				k.right_paired = right_paired;
				status_fresh = true;
				// A battery low, as PICO OS warns: once as it reaches level 1 (SteamVR has it from the driver).
				for (int i = 0; i < 2; i++) {
					const bool connected = i == 0 ? left : right;
					const vr::TrackedDeviceIndex_t d = system->GetTrackedDeviceIndexForControllerRole(
					    i == 0 ? vr::TrackedControllerRole_LeftHand : vr::TrackedControllerRole_RightHand);
					vr::ETrackedPropertyError pe = vr::TrackedProp_Success;
					const bool has = connected && d != vr::k_unTrackedDeviceIndexInvalid &&
					                 system->GetBoolTrackedDeviceProperty(d, vr::Prop_DeviceProvidesBatteryStatus_Bool, &pe) &&
					                 pe == vr::TrackedProp_Success;
					const float charge = has ? system->GetFloatTrackedDeviceProperty(d, vr::Prop_DeviceBatteryPercentage_Float, &pe) : -1;
					const int level = pico4_settings_battery_level(has && pe == vr::TrackedProp_Success, charge);
					if (!setup_pending && pico4_settings_battery_low(k.battery[i], level)) {
						show_notice(i == 0 ? "notice_battery_left" : "notice_battery_right", now);
					}
					k.battery[i] = level;
				}
			}
			status.answers.clear();
		}
		if (pair.poll()) {
			// The other hand reconnecting by itself while this one is listened for.
			for (; pair_told < pair.answers.size(); pair_told++) {
				const int other = pico4_pairing_connected(pair.answers[pair_told].c_str());
				if (other != 0) {
					(other == 1 ? k.left : k.right) = true;
					tab_dirty = front_dirty = true;
				}
			}
		}
		if (pair.done && k.pairing != 0) {
			const int result = pair.answers.empty() ? -1 : pico4_pairing_answer(pair.answers.back().c_str());
			if (result == 1) {
				// Connected now, before the next status: hands-free pairing must not take the other hand.
				(k.pairing == 1 ? k.left : k.right) = true;
			} else if (!k.hands_free) {
				k.message = "controller_pair_failed";
			}
			k.pairing = 0;
			next_status = 0; // the new state, now
			tab_dirty = front_dirty = true;
		}
		// Hands-free pairing: nothing can point at a panel while no controller is there. A paired
		// controller away (battery out, asleep) is waited for: a listening would make the station forget it.
		const int free_hand =
		    pico4_pairing_hands_free(!k.left && pico4_pairing_may_listen(k.left_paired),
		                             !k.right && pico4_pairing_may_listen(k.right_paired),
		                             k.last_hands_free);
		if (status_fresh && free_hand != 0 &&
		    pico4_settings_rescue(setup_pending, k.known, k.left, k.right, k.pairing, now - reconnect_from,
		                          PICO4_PAIRING_WAIT_S)) {
			show_front(true);
			k.last_hands_free = free_hand;
			start_pairing(free_hand, true);
			// SteamVR's dashboard (Steam's home) hides the panel, and nothing can point at it now:
			// closed, as the setup closes it for its own panel.
			static const char *const close_dashboard[] = {"pico4-steamvr-switch", "dashboard", "off", nullptr};
			if (overlay->IsDashboardVisible() && dashboard_off.pid <= 0 && dashboard_off.start(close_dashboard, false)) {
				printf("overpressure-settings: SteamVR's dashboard closed for the controllers in front\n");
				fflush(stdout);
			}
		}
		dashboard_off.poll();
		// Both there: the panel in front goes after a moment.
		if (front_shown && k.left && k.right) {
			if (both_since == 0) {
				both_since = now;
			} else if (now - both_since >= kBothShown) {
				show_front(false);
			}
		}
		if (front_shown) {
			placement.follow(overlay, system, front, now);
		}
		if (shown_notice.key != nullptr && now - shown_notice.at >= PICO4_NOTICE_S) {
			overlay->HideOverlay(notice);
			shown_notice = {};
		}

		// The updater: its status every second while the updates page or the home shows, and a step's start.
		if (up.starter.poll()) {
			if (up.starter.status != 0) {
				up.message = "updates_start_failed";
				up.started = 0; // the status as it is, again
			}
			up.next = 0;
			tab_dirty = true;
		}
		const bool reads_updates = s.page == PICO4_SETTINGS_UPDATES || s.page == PICO4_SETTINGS_HOME;
		if (visible && reads_updates && !up.reader.active() && now >= up.next) {
			up.next = now + (s.page == PICO4_SETTINGS_UPDATES ? 1 : 5);
			const char *const argv[] = {"overpressure-update", "status", nullptr};
			up.reader.start(argv, true);
		}
		if (up.reader.poll()) {
			struct pico4_updates latest;
			const long long wall = (long long)time(nullptr);
			if (up.reader.status == 0 && pico4_updates_parse(up.reader.out.c_str(), &latest) &&
			    pico4_updates_take(&latest, up.started, wall, kStepHold)) {
				up.started = 0;
				if (memcmp(&latest, &up.status, sizeof(latest)) != 0) {
					up.status = latest;
					tab_dirty = true;
				}
			}
		}
		// What moves: the spinners, the bars that cannot measure, a pairing's countdown.
		const bool moving = (s.page == PICO4_SETTINGS_UPDATES && updates_moving(up.status)) ||
		                    (s.page == PICO4_SETTINGS_CONTROLLERS && k.pairing != 0);
		if (visible && moving && now - up.animated >= kAnimation) {
			up.animated = now;
			tab_dirty = true;
		}
		if (front_shown && (k.pairing != 0 || !k.known)) {
			front_dirty = true;
		}

		// Once before anyone looks, so that the tab never opens blank.
		if (tab_dirty && (visible || !drawn)) {
			drawn = true;
			draw_tab(tab_surface, s, texts, now);
			if (!texture_show(gpu, tab_texture, tab_surface, overlay, tab)) {
				fprintf(stderr, "overpressure-settings: image not accepted\n");
			}
			tab_dirty = false;
		}
		if (front_dirty && front_shown) {
			draw_front(front_surface, s, texts, now);
			if (!texture_show(gpu, front_texture, front_surface, overlay, front)) {
				fprintf(stderr, "overpressure-settings: image not accepted\n");
			}
			front_dirty = false;
		}
		usleep(visible || front_shown || shown_notice.key != nullptr ? 16000 : 200000);
	}
	pair.finish();
	unpair.finish();
	status.finish();
	cairo_surface_destroy(tab_surface);
	cairo_surface_destroy(front_surface);
	cairo_surface_destroy(notice_surface);
	overlay->DestroyOverlay(notice);
	overlay->DestroyOverlay(front);
	overlay->DestroyOverlay(tab);
	vrs.shutdown();
	return 0;
}
