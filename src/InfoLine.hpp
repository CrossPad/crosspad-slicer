// SPDX-License-Identifier: GPL-3.0-or-later
/// The info line: the one line under the waveform that says what to do next.
///
/// It is a single-line label that ends a text it has no room for in dots, so
/// a sentence that is too long loses its last words -- the ones that say what
/// to press. Every sentence the line can show is listed here, and
/// tests/test_info_line.cpp measures each of them in the line's font: a new
/// one that does not fit fails `ctest` instead of reaching a board.
///
/// A file name can be any length, so a line that carries one puts it through
/// with_name(), which shortens the name in its middle until the words after
/// it are back on the line.
#pragma once

#include "lvgl.h"

#include <cstdint>
#include <string>

namespace slicer_info {

/// The width the sentences are written for. The board's line is 310 px (the
/// 320 px screen less the screen's 5 px padding on each side); the PC
/// simulator draws the screen 4 px narrower.
constexpr int32_t kWidth = 306;

inline const lv_font_t* font() { return &lv_font_montserrat_10; }

/// True when @p text stays on one line of @p width px. It is the label's own
/// test: LV_LABEL_LONG_DOT puts the dots in a text that would wrap.
/// (lv_text_get_size: public with this signature on LVGL 9.3 and 9.4+.)
inline bool fits(const char* text, int32_t width = kWidth)
{
    lv_point_t one, wrapped;
    lv_text_get_size(&one, text, font(), 0, 0, LV_COORD_MAX, LV_TEXT_FLAG_NONE);
    lv_text_get_size(&wrapped, text, font(), 0, 0, width, LV_TEXT_FLAG_NONE);
    return wrapped.y <= one.y;
}

/// Where a line's file name goes: with_name() puts it in place of this.
constexpr char kNameMark[] = "{}";

/// @p line with @p name in place of its "{}". A name the line has no room for
/// keeps its start and its end with ".." between ("rec_001_p+3..00.wav"), so
/// what follows it is still read. A line with no "{}" comes back as it is.
inline std::string with_name(const std::string& line, const std::string& name, int32_t width = kWidth)
{
    const size_t at = line.find(kNameMark);
    if (at == std::string::npos) return line;
    const std::string before = line.substr(0, at);
    const std::string after = line.substr(at + sizeof(kNameMark) - 1);
    std::string out = before + name + after;
    if (fits(out.c_str(), width)) return out;
    /* One character less at a time; the end keeps a third of what is left
     * (at most 8: ".wav" and the take's number). */
    constexpr size_t kLeast = 6;
    for (size_t keep = name.size() > 2 ? name.size() - 2 : 0; keep >= kLeast; --keep) {
        const size_t tail = keep / 3 < 8 ? keep / 3 : 8;
        out = before + name.substr(0, keep - tail) + ".." + name.substr(name.size() - tail) + after;
        if (fits(out.c_str(), width)) break;
    }
    return out;   // still too long with 6 characters of the name: the label's dots do the rest
}

// ── the sentences ──────────────────────────────────────────────────────────
// X(name, text): said as it is.
#define SLICER_INFO_FIXED(X)                                                                \
    X(kPick,            "Pick a take -- or press SLICE on one in the Recorder.")            \
    X(kFree,            "FREE: hit a pad -- the loop plays -- then hit pads to cut it.")    \
    X(kKitNotSaved,     "Not saved: bad folder name, or the card is busy.")                 \
    X(kSnapOn,          "SNAP on: each cut on the zero crossing before it, no clicks.")     \
    X(kSnapOff,         "SNAP off: the cuts stay where they are put.")                      \
    X(kFxNeedsTake,     "Pick a take first -- FX works on the loop being sliced.")          \
    /* said before the engine's own reason, whatever its length */                          \
    X(kNotOpened,       "Not opened: ")                                                     \
    X(kNotSaved,        "Not saved: ")                                                      \
    X(kFxNotApplied,    "FX not applied: ")

// F(name, format, the widest arguments it is given): numbers go in with
// snprintf, then a "{}" takes the file or kit name through with_name().
#define SLICER_INFO_FORMATS(F)                                                              \
    F(kReading,         "Reading {} ...")                                                   \
    F(kNotOpenedWav,    "Not opened: {} -- 16-bit WAV only.")                               \
    F(kPitch,           "Pitch %+d st, varispeed: PLAY, the pads and KIT hear it.", -12)    \
    F(kAttack,          "Attack %u ms on every slice -- pads play it, KIT writes it.", 500u) \
    F(kCutting,         "Cutting: %u slices -- dark pads cut, lit pads play their cut.", 16u) \
    F(kSlice,           "Slice %d/%u   %.3f - %.3f s   (%.3f s)", 16, 16u, 599.999, 599.999, 599.999) \
    F(kFxOn,            "FX on: {} -- the slices and KIT play it.")                         \
    F(kFxOnNormBusy,    "FX on, not normalized (card busy): {}")                            \
    F(kFxOnFullLevel,   "FX on, already at full level: {}")                                 \
    F(kSavedUserKit,    "Saved the User kit {} -- Kits, PERF.")                             \
    F(kSavedSliceKit,   "Saved the Slice kit {} -- Kits, SLICE.")                           \
    F(kOnTrack,         "Saved {} -- track %d plays it now.", 8)

#define SLICER_INFO_DECLARE(name, text, ...) inline constexpr char name[] = text;
SLICER_INFO_FIXED(SLICER_INFO_DECLARE)
SLICER_INFO_FORMATS(SLICER_INFO_DECLARE)
#undef SLICER_INFO_DECLARE

}  // namespace slicer_info
