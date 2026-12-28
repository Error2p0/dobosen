#include "params.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <sstream>

const ParamInfo PARAM_INFO[PARAM_COUNT] = {
    {"corner_to_arc_angle", "Corner-to-arc angle threshold", "deg"},
    {"slot_angle", "Slot corners sharper than", "deg"},
    {"pat_radius", "Tap-bend radii below", "mm"},
    {"arc_to_slot_radius", "Arc-to-slot radius", "mm"},
    {"k_pos_tap", "Bend strength + (tapping)", "x"},
    {"k_pos_cont", "Bend strength + (continuous)", "x"},
    {"k_neg_tap", "Bend strength - (tapping)", "x"},
    {"k_neg_cont", "Bend strength - (continuous)", "x"},
    {"auto_acc", "Automatic acceleration (unused)", ""},
    {"start_comp", "Start length compensation", "mm"},
    {"end_comp", "End length compensation", "mm"},
    {"cutter_radius", "Engraver cutter radius", "mm"},
    {"cutter_radius_k", "Cutter radius factor", "x"},
    {"chord_error", "Chord error", "mm"},
    {"line_step", "Line step", "mm"},
    {"splice_angle", "Splice angle", "deg"},
    {"densify", "Points between nodes", ""},
    {"mode", "Run mode (0 = work, 1 = test)", ""},
    {"x_pulses_per_mm", "Feed: pulses per mm", "p/mm"},
    {"x_home_speed", "Feed: home speed", "mm/min"},
    {"x_manual_speed", "Feed: manual speed", "mm/min"},
    {"x_acc", "Feed: acceleration", ""},
    {"x_home_offset", "Feed: home offset", "mm"},
    {"x_home_offset_speed", "Feed: home offset speed", "mm/min"},
    {"x_auto_speed", "Feed: automatic speed", "mm/min"},
    {"y_pulses_per_deg", "Bender: pulses per degree", "p/deg"},
    {"y_home_speed", "Bender: home speed", "deg/min"},
    {"y_manual_speed", "Bender: manual speed", "deg/min"},
    {"y_acc", "Bender: acceleration", ""},
    {"y_home_offset", "Bender: home offset", "deg"},
    {"y_home_offset_speed", "Bender: home offset speed", "deg/min"},
    {"y_auto_speed", "Bender: automatic speed", "deg/min"},
    {"z_pulses_per_deg", "Cutter lift: pulses per degree", "p/deg"},
    {"z_home_speed", "Cutter lift: home speed", "deg/min"},
    {"z_manual_speed", "Cutter lift: manual speed", "deg/min"},
    {"z_acc", "Cutter lift: acceleration", ""},
    {"z_home_offset", "Cutter lift: home offset", "deg"},
    {"z_home_offset_speed", "Cutter lift: home offset speed", "deg/min"},
    {"z_auto_speed", "Cutter lift: automatic speed", "deg/min"},
    {"a_pulses_per_deg", "Cutter swing: pulses per degree", "p/deg"},
    {"a_home_speed", "Cutter swing: home speed", "deg/min"},
    {"a_manual_speed", "Cutter swing: manual speed", "deg/min"},
    {"a_acc", "Cutter swing: acceleration", ""},
    {"a_home_offset", "Cutter swing: home offset", "deg"},
    {"a_home_offset_speed", "Cutter swing: home offset speed", "deg/min"},
    {"a_auto_speed", "Cutter swing: automatic speed", "deg/min"},
    {"blade_angle", "Cutter blade angle", "deg"},
    {"cutter_rotate_control", "Cutter rotate control", ""},
    {"updown_control", "Cutter lift type (1 = motor)", ""},
    {"detect", "Cutter position detect", ""},
    {"detect_delay", "Cutter detect delay", "ms"},
    {"down_stroke", "Slot depth, front (lift angle)", "deg"},
    {"front_swing_mode", "Front slots: 0 = swing, 1 = straight", ""},
    {"front_swing_max", "Front slots: max swing", "deg"},
    {"slot_control", "Inside corners: 0 = from back, 1 = from front", ""},
    {"back_swing_mode", "Back slots: 0 = swing, 1 = straight", ""},
    {"back_swing_max", "Back slots: max swing", "deg"},
    {"forward_control", "Cutter forward/back motor", ""},
    {"seek_before_forward", "Seek zero before forward", ""},
    {"stroke_1", "Cut stroke 1", ""},
    {"stroke_2", "Cut stroke 2", ""},
    {"stroke_3", "Cut stroke 3", ""},
    {"retreat", "Cut-off stroke", ""},
    {"sequence", "Slot sequence (P,N swing; D,U down/up)", ""},
    {"times", "Slot passes", ""},
    {"feed_mode", "Feed type (0 = rollers)", ""},
    {"hand_stroke", "Mechanical hand stroke", "mm"},
    {"bender_type", "Bender type (2 = double)", ""},
    {"pos_space", "Bender backlash +", "deg"},
    {"neg_space", "Bender backlash -", "deg"},
    {"max_bend", "Maximum bender angle", "deg"},
    {"bend_distance", "Distance cutter to bender", "mm"},
    {"bender_delay", "Bender in/out delay", "ms"},
    {"encoder_pulses_per_mm", "Encoder: pulses per mm", "p/mm"},
    {"back_down_stroke", "Slot depth, back (lift angle)", "deg"},
    {"pos_arc_corr", "Arc length correction +", ""},
    {"neg_arc_corr", "Arc length correction -", ""},
    {"pause_s", "Pause between pieces", "s"},
    {"has_encoder", "Use feed encoder (0/1)", ""},
    {"encoder_tolerance", "Encoder tolerance", "mm"},
    {"save_offset", "Save contour offset", ""},
    {"invert_end_swing", "Invert swing at piece ends (0/1)", ""},
    {"feed_retract", "Strip retract distance", "mm"},
    {"arc_join_angle", "Arc join angle", "deg"},
    {"tap_encoder", "Encoder check while tapping", ""},
    {"test_radius", "Test radius", "mm"},
    {"test_length", "Test length", "mm"},
    {"press_encoder", "Encoder check while bending", ""},
    {"max_radius", "Treat radii above as straight", "mm"},
    {"tap_back", "Tap release angle", "deg"},
    {"line_start_comp", "Line start compensation", "mm"},
    {"start_swing_comp", "Start swing compensation", "deg"},
    {"end_swing_comp", "End swing compensation", "deg"},
    {"max_segment", "Maximum segment", "mm"},
    {"x_scale", "Drawing X correction", "x"},
    {"y_scale", "Drawing Y correction", "x"},
    {"back_to_front_angle", "Back-to-front angle", "deg"},
};

// Defaults: the values found on the DBX-A130X these files were taken from
// (parameter group "strip with edge"), so that simulation works out of the box.
static const double DEFAULTS[PARAM_COUNT] = {
    20, 20, 17, .1, 1, 1, 1, 1, .1, 0, 0, 0, 1, .1, 2, 3, 20, 0,
    157.952513532628, -5000, 6000, .3, 5, 5000, 8000,
    166.66666666667, 6000, 8000, 3, -70, 8000, 8000,
    36.23636363, -2000, 9000, .2, 1, 10000, 20000,
    27.777777777, -6000, 6000, .1, 34, 5000, 6000,
    61, 0, 1, 0, 2000, 178, 0, 14.5, 0, 1, 0, 0, 1, 3, 4, 0, 0,
    0, 1, 0, 500, 2, 16.2, 13.2, 80, 301, 2000, 106.395709395781, 178, 0, 0, 8, 1, .15,
    1, 1, 303, .2, 0, 50, 500, 0, 550, 25, 0, 0, 0, 5, 1, 1, 0};

static const double DEFAULT_BEND[][2] = {
    {16, 560}, {17, 462.5}, {18, 396}, {19, 305.5}, {20, 226}, {21, 169}, {22, 129}, {23, 99},
    {24, 78}, {25, 62.6}, {26, 52}, {27, 44.5}, {28, 38.39}, {29, 34}, {30, 30.39}, {31, 27.6},
    {32, 25}, {33, 23.5}, {34, 21.69}, {35, 19.3}, {36, 18}, {37, 17.19}, {38, 16.89}, {39, 16},
    {40, 15}, {41, 14}, {42, 13.6}, {43, 13.19}, {44, 13.09}, {45, 13}, {46, 11.8}, {47, 10.6},
    {48, 10}, {49, 9.5}, {50, 9}, {51, 8.5}, {52, 8}};

Params::Params() : seq("PDNU"), offset(0.6), gap(20), spinUpMs(300), holesClockwise(0), cardNo(0), material(EDGED) {
    std::memcpy(v, DEFAULTS, sizeof v);
    for (int i = 0; i < MATERIAL_FIELDS; i++) stash[i] = materialField(i);
    for (size_t i = 0; i < sizeof DEFAULT_BEND / sizeof DEFAULT_BEND[0]; i++)
        bendPos.push_back(std::make_pair(DEFAULT_BEND[i][0], DEFAULT_BEND[i][1]));
    bendNeg = bendPos;
    spacing.push_back(std::make_pair(40., 1.5));
    spacing.push_back(std::make_pair(100., 2.));
    spacing.push_back(std::make_pair(240., 3.));
    spacing.push_back(std::make_pair(0., 4.));
}

static const ParamId MATERIAL_ID[] = {FSWING_MODE, FSWING_MAX, BSWING_MODE, BSWING_MAX, SLOT_CTL, DOWN_STROKE,
                                      BACK_DOWN_STROKE, K_POSPAT, K_POSCONT, K_NEGPAT, K_NEGCONT};

double& Params::materialField(int i) {
    const int n = sizeof MATERIAL_ID / sizeof MATERIAL_ID[0];
    return i < n ? v[MATERIAL_ID[i]] : i == n ? offset : holesClockwise;
}
const char* Params::materialKey(int i) {
    const int n = sizeof MATERIAL_ID / sizeof MATERIAL_ID[0];
    return i < n ? PARAM_INFO[MATERIAL_ID[i]].key : i == n ? "contour_offset" : "holes_clockwise";
}
void Params::setMaterial(int m) {
    if (m == material) return;
    for (int i = 0; i < MATERIAL_FIELDS; i++) std::swap(materialField(i), stash[i]);
    material = m;
}
void Params::copyMaterial(const Params& from) {
    Params f = from;
    for (int i = 0; i < MATERIAL_FIELDS; i++) stash[i] = f.materialField(i);
}

double Params::bendAngle(double r, bool positive) const {
    const Table& t = positive ? bendPos : bendNeg;
    if (t.empty()) return 0;
    if (r >= t.front().second) return t.front().first;
    for (size_t i = 1; i < t.size(); i++) {
        if (r >= t[i].second) {
            double d = t[i - 1].second - t[i].second;
            if (d <= 0) return t[i].first;
            return t[i].first - (t[i].first - t[i - 1].first) * (r - t[i].second) / d;
        }
    }
    return t.back().first;
}

double Params::pointSpacing(double r) const {
    for (size_t i = 0; i < spacing.size(); i++)
        if (spacing[i].first <= 0 || r <= spacing[i].first) return spacing[i].second;
    return 4;
}

std::string Params::unsupported() const {
    if (v[UPDN_CTL] != 1) return "The cutter lift is not motor driven (updown_control must be 1).";
    if (v[BENDER] != 2) return "Only the double bender is supported (bender_type must be 2).";
    if (v[FWD_CTL] != 0) return "A forward/back cutter motor is not supported (forward_control must be 0).";
    if (v[FEED_MODE] != 0) return "Only roller feed is supported (feed_mode must be 0).";
    static const ParamId pos[] = {X_PPU, Y_PPU, Z_PPU, A_PPU, X_ACC, Y_ACC, Z_ACC, A_ACC, X_AUTOV,
                                  Y_AUTOV, Z_AUTOV, A_AUTOV, X_MANV, Y_MANV, Z_MANV, A_MANV,
                                  X_ZOFFV, Y_ZOFFV, Z_ZOFFV, A_ZOFFV, TIMES, BEND_DIST};
    for (size_t i = 0; i < sizeof pos / sizeof pos[0]; i++)
        if (!(v[pos[i]] > 0)) return std::string("Must be greater than zero: ") + PARAM_INFO[pos[i]].key;
    if (v[Y_HOMEV] == 0 || v[Z_HOMEV] == 0 || v[A_HOMEV] == 0) return "Home speeds must not be zero.";
    if (v[HAS_ENC] > .5 && !(v[ENC_PPU] > 0)) return "encoder_pulses_per_mm must be greater than zero.";
    if (!(v[XK] > 0) || !(v[YK] > 0)) return "Drawing correction factors must be greater than zero.";
    if (v[MAX_BEND] <= 0 || v[MAX_BEND] > 120) return "max_bend is out of range.";
    if (v[DOWN_STROKE] < 0 || v[DOWN_STROKE] > 200 || v[BACK_DOWN_STROKE] < 0 || v[BACK_DOWN_STROKE] > 200)
        return "The slot depth (cutter lift angle) must be between 0 and 200 degrees.";
    if (v[FSWING_MAX] < -90 || v[FSWING_MAX] > 90 || v[BSWING_MAX] < -90 || v[BSWING_MAX] > 90)
        return "The maximum swing must not exceed 90 degrees.";
    bool down = false;
    for (size_t i = 0; i < seq.size(); i++) {
        if (!std::strchr("PNDU", seq[i]) || !seq[i]) return "The slot sequence may only contain P, N, D and U.";
        if (seq[i] == 'D') down = true;
        if (seq[i] == 'U') down = false;
    }
    if (seq.empty() || down) return "The slot sequence must end with the cutter up (U).";
    if (bendPos.size() < 2 || bendNeg.size() < 2) return "The bend table is missing.";
    return "";
}

std::vector<std::string> Params::warnings() const {
    std::vector<std::string> w;
    static const ParamId zero[] = {START_COMP, END_COMP, CUT_R, POS_ARC_CORR, NEG_ARC_CORR,
                                   LINE_START_COMP, START_SWING_COMP, END_SWING_COMP,
                                   BACK2FRONT_ANG, PRESS_ENC, PAT_ENC, ROT_CTL};
    for (size_t i = 0; i < sizeof zero / sizeof zero[0]; i++)
        if (v[zero[i]] != 0) w.push_back(std::string("Setting ignored: ") + PARAM_INFO[zero[i]].label);
    return w;
}

static bool number(const std::string& s, double& d) {
    const char* b = s.c_str();
    char* e = 0;
    d = std::strtod(b, &e);
    return e != b && std::isfinite(d);
}

static std::vector<std::string> lines(const std::string& t) {
    std::vector<std::string> r;
    std::string cur;
    for (size_t i = 0; i <= t.size(); i++) {
        if (i == t.size() || t[i] == '\n' || t[i] == '\r') {
            if (cur.find_first_not_of(" \t") != std::string::npos) r.push_back(cur);
            cur.clear();
        } else cur += t[i];
    }
    return r;
}

std::string parseSysIni(const std::string& text, Params& p) {
    std::vector<std::string> l = lines(text);
    if (l.size() != PARAM_COUNT) {
        char b[120];
        std::sprintf(b, "Expected %d parameter lines, found %d.", (int)PARAM_COUNT, (int)l.size());
        return b;
    }
    Params q = p;
    for (int i = 0; i < PARAM_COUNT; i++) {
        size_t a = l[i].find_first_not_of(" \t");
        size_t e = l[i].find_first_of(" \t,", a);
        std::string tok = l[i].substr(a, e == std::string::npos ? e : e - a);
        if (i == SEQ) { q.seq = tok; q.v[i] = 0; continue; }
        if (!number(tok, q.v[i])) return std::string("Not a number: ") + PARAM_INFO[i].key;
    }
    p = q;
    return "";
}

static std::string parsePairs(const std::string& text, Table& t) {
    Table r;
    std::vector<std::string> l = lines(text);
    for (size_t i = 0; i < l.size(); i++) {
        for (size_t k = 0; k < l[i].size(); k++) if (l[i][k] == ',') l[i][k] = ' ';
        std::istringstream s(l[i]);
        std::string a, b;
        double x, y;
        if (!(s >> a >> b) || !number(a, x) || !number(b, y)) return "Bad table line: " + l[i];
        r.push_back(std::make_pair(x, y));
    }
    if (r.empty()) return "Empty table.";
    t = r;
    return "";
}

std::string parseTable(const std::string& text, Table& t) {
    Table r;
    std::string e = parsePairs(text, r);
    if (!e.empty()) return e;
    while (!r.empty() && r.back().first == 0 && r.back().second == 0) r.pop_back();
    if (r.size() < 2) return "The bend table needs at least two lines.";
    for (size_t i = 0; i < r.size(); i++) {
        if (r[i].first <= 0 || r[i].second <= 0) return "Bend table values must be greater than zero.";
        if (i && (r[i].first <= r[i - 1].first || r[i].second > r[i - 1].second))
            return "The bend table must have rising angles and falling radii.";
    }
    t = r;
    return "";
}

std::string parseSpacing(const std::string& text, Table& t) {
    Table r;
    std::string e = parsePairs(text, r);
    if (!e.empty()) return e;
    for (size_t i = 0; i < r.size(); i++)
        if (r[i].second < 0.5) return "Point spacing must be at least 0.5 mm.";
    t = r;
    return "";
}

void parseFormText(const std::string& text, Params& p) {
    std::vector<std::string> l = lines(text);
    double d;
    if (l.size() > 2 && number(l[2], d) && d >= 0 && d <= 500) p.gap = d;
    if (l.size() > 5 && number(l[5], d) && std::fabs(d) <= 10) p.offset = d;
}

static void putTable(std::ostringstream& o, const char* name, const Table& t) {
    o << "[" << name << "]\n";
    for (size_t i = 0; i < t.size(); i++) o << t[i].first << ", " << t[i].second << "\n";
}

std::string saveConfig(const Params& p) {
    std::ostringstream o;
    o.precision(15);
    o << "[settings]\n";
    for (int i = 0; i < PARAM_COUNT; i++) {
        o << PARAM_INFO[i].key << " = ";
        if (i == SEQ) o << p.seq; else o << p.v[i];
        o << "\n";
    }
    o << "contour_offset = " << p.offset << "\npiece_gap = " << p.gap
      << "\nspin_up_ms = " << p.spinUpMs << "\nholes_clockwise = " << p.holesClockwise << "\ncard_number = " << p.cardNo << "\n";
    // Last key before the sections: files without it come from version 1.0.
    o << "material = " << p.material << "\n[other_material]\n";
    for (int i = 0; i < MATERIAL_FIELDS; i++) o << Params::materialKey(i) << " = " << p.stash[i] << "\n";
    putTable(o, "bend_positive", p.bendPos);
    putTable(o, "bend_negative", p.bendNeg);
    putTable(o, "spacing", p.spacing);
    return o.str();
}

static std::string trim(const std::string& s) {
    size_t a = s.find_first_not_of(" \t"), b = s.find_last_not_of(" \t");
    return a == std::string::npos ? "" : s.substr(a, b - a + 1);
}

std::string loadConfig(const std::string& text, Params& p) {
    Params q = p;
    std::vector<std::string> l = lines(text);
    std::string section, tables[3];
    for (size_t i = 0; i < l.size(); i++) {
        std::string s = trim(l[i]);
        if (s[0] == ';') continue;
        if (s[0] == '[') { section = s; continue; }
        if (section == "[bend_positive]") { tables[0] += s + "\n"; continue; }
        if (section == "[bend_negative]") { tables[1] += s + "\n"; continue; }
        if (section == "[spacing]") { tables[2] += s + "\n"; continue; }
        size_t eq = s.find('=');
        if (eq == std::string::npos) return "Bad line: " + s;
        std::string k = trim(s.substr(0, eq)), val = trim(s.substr(eq + 1));
        if (k == PARAM_INFO[SEQ].key) { q.seq = val; continue; }
        double d;
        if (!number(val, d)) return "Not a number: " + k;
        if (section == "[other_material]") {
            for (int j = 0; j < MATERIAL_FIELDS; j++) if (k == Params::materialKey(j)) q.stash[j] = d;
            continue;
        }
        if (k == "contour_offset") q.offset = d;
        else if (k == "material") q.material = d > .5 ? EDGED : FLAT;
        else if (k == "piece_gap") q.gap = d;
        else if (k == "spin_up_ms") q.spinUpMs = d;
        else if (k == "holes_clockwise") q.holesClockwise = d;
        else if (k == "card_number") q.cardNo = (int)d;
        else for (int j = 0; j < PARAM_COUNT; j++) if (k == PARAM_INFO[j].key) q.v[j] = d;
    }
    std::string e;
    if (!tables[0].empty() && !(e = parseTable(tables[0], q.bendPos)).empty()) return e;
    if (!tables[1].empty() && !(e = parseTable(tables[1], q.bendNeg)).empty()) return e;
    if (!tables[2].empty() && !(e = parseSpacing(tables[2], q.spacing)).empty()) return e;
    p = q;
    return "";
}
