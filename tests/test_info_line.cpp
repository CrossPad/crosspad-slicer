// SPDX-License-Identifier: GPL-3.0-or-later
// The info line under the waveform is one line that ends in dots when its
// text is too long, and it is the screen's only guidance: a sentence must fit
// whole. Each one in src/InfoLine.hpp is measured here in the line's font.

#include <catch2/catch_test_macros.hpp>

#include "InfoLine.hpp"

#include <cstdio>
#include <fstream>
#include <regex>
#include <sstream>
#include <string>
#include <vector>

namespace info = slicer_info;

namespace {

struct Line {
    const char* name;
    std::string text;
};

/// Every sentence: the formats with the widest numbers they are given, the
/// file name still a "{}".
std::vector<Line> all_lines()
{
    lv_init();   // once is enough; again is harmless
    std::vector<Line> v;
#define FIXED(name, text) v.push_back({#name, text});
#define FORMAT(name, format, ...)                                        \
    {                                                                    \
        char b[200];                                                     \
        std::snprintf(b, sizeof(b), format __VA_OPT__(, ) __VA_ARGS__);  \
        v.push_back({#name, b});                                         \
    }
    SLICER_INFO_FIXED(FIXED)
    SLICER_INFO_FORMATS(FORMAT)
#undef FIXED
#undef FORMAT
    return v;
}

bool has_name(const std::string& line) { return line.find(info::kNameMark) != std::string::npos; }

const char kTake[] = "rec_001.wav";                             // what the Recorder names a take
const char kLongName[] = "rec_001_p+12k_h125_l8000_norm.wav";   // ... after FX and NORM

}  // namespace

TEST_CASE("the measure is the board's", "[info]")
{
    lv_init();
    /* v1.1.5-rc2 on a board (310 px): the 67-character hint ended
     * "... in the Recorder and press SLIC..." */
    CHECK_FALSE(info::fits("Pick a take -- or record one in the Recorder and press SLICE there.", 310));
    CHECK(info::fits("Pick a take -- or record one in the Recorder and press SLIC...", 310));
    CHECK_FALSE(info::fits("Pick a take -- or record one in the Recorder and press SLICE...", 310));
}

TEST_CASE("every sentence fits the line", "[info]")
{
    for (const Line& l : all_lines()) {
        const std::string shown = info::with_name(l.text, kTake);
        INFO(l.name << ": " << shown);
        CHECK(info::fits(shown.c_str()));
        if (has_name(l.text)) CHECK(shown.find(kTake) != std::string::npos);   // the take's name whole
    }
    /* An unreadable take: the engine's "cannot read <name>" is the name. */
    const std::string bad = info::with_name(info::kNotOpenedWav, std::string("cannot read ") + kTake);
    INFO(bad);
    CHECK(info::fits(bad.c_str()));
    CHECK(bad.find(kTake) != std::string::npos);
}

TEST_CASE("a long file name gives way to the words after it", "[info]")
{
    const std::string names[] = {kLongName, std::string(100, 'x') + ".wav"};
    for (const Line& l : all_lines()) {
        if (!has_name(l.text)) continue;
        const size_t at = l.text.find(info::kNameMark);
        const std::string before = l.text.substr(0, at), after = l.text.substr(at + 2);
        for (const std::string& name : names) {
            const std::string shown = info::with_name(l.text, name);
            INFO(l.name << ": " << shown);
            CHECK(info::fits(shown.c_str()));
            CHECK(shown.compare(0, before.size(), before) == 0);
            REQUIRE(shown.size() >= after.size());
            CHECK(shown.compare(shown.size() - after.size(), after.size(), after) == 0);
            if (shown.find(name) == std::string::npos) {
                /* Shortened: its start, "..", its end. */
                CHECK(shown.find(name.substr(0, 4)) != std::string::npos);
                CHECK(shown.find("..") != std::string::npos);
                CHECK(shown.find(name.substr(name.size() - 2) + after) != std::string::npos);
            }
        }
    }
}

TEST_CASE("with_name leaves the rest alone", "[info]")
{
    lv_init();
    CHECK(info::with_name("No name here.", "rec_001.wav") == "No name here.");
    CHECK(info::with_name("FX on: {}", "a.wav") == "FX on: a.wav");
    CHECK(info::with_name("{}", "") == "");
    /* A narrower line than the sentences were written for takes more of the name. */
    const std::string narrow = info::with_name(info::kNotOpenedWav, std::string("cannot read ") + kTake, 240);
    CHECK(info::fits(narrow.c_str(), 240));
    CHECK(narrow.find("-- 16-bit WAV only.") != std::string::npos);
}

TEST_CASE("the app takes its sentences from the table", "[info]")
{
    /* A text written straight into the call is one this test never measures. */
    std::ifstream f(SLICER_APP_SOURCE);
    REQUIRE(f.good());
    std::stringstream ss;
    ss << f.rdbuf();
    const std::string src = ss.str();
    const std::regex direct(R"((set_text\(s_info|say_named\(|say_reason\()[^;]*"[^"\n;]+")");
    std::smatch m;
    const bool found = std::regex_search(src, m, direct);
    INFO("a literal on the info line: " << (found ? m.str() : std::string()));
    CHECK_FALSE(found);
}
