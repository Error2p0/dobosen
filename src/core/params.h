// Machine parameters. Same 97 values, same order, as the original program's
// SysPara\SYS_n.ini so that existing calibration can be imported unchanged.
#pragma once
#include <string>
#include <utility>
#include <vector>

enum ParamId {
    CORNER2ARC_ANG, SLOT_ANG, PAT_R, ARC2SLOT_R, K_POSPAT, K_POSCONT, K_NEGPAT, K_NEGCONT,
    AUTO_ACC, START_COMP, END_COMP, CUT_R, CUT_RK, CHORD_ERR, LINE_STEP, SPLICE_ANG, DENSIFY, MODE,
    X_PPU, X_HOMEV, X_MANV, X_ACC, X_ZOFF, X_ZOFFV, X_AUTOV,
    Y_PPU, Y_HOMEV, Y_MANV, Y_ACC, Y_ZOFF, Y_ZOFFV, Y_AUTOV,
    Z_PPU, Z_HOMEV, Z_MANV, Z_ACC, Z_ZOFF, Z_ZOFFV, Z_AUTOV,
    A_PPU, A_HOMEV, A_MANV, A_ACC, A_ZOFF, A_ZOFFV, A_AUTOV,
    BLADE_ANG, ROT_CTL, UPDN_CTL, DETECT, DETECT_DLY, DOWN_STROKE, FSWING_MODE, FSWING_MAX,
    SLOT_CTL, BSWING_MODE, BSWING_MAX, FWD_CTL, SEEK0, STROKE1, STROKE2, STROKE3, RETREAT,
    SEQ, TIMES, FEED_MODE, HAND_STROKE, BENDER, POS_SPACE, NEG_SPACE, MAX_BEND, BEND_DIST,
    BENDER_DLY, ENC_PPU, BACK_DOWN_STROKE, POS_ARC_CORR, NEG_ARC_CORR, PAUSE_S, HAS_ENC, ENC_PREC,
    SAVE_OFFSET, INV_ENDSWING, FEED_ZERO, ARC_JOIN_ANG, PAT_ENC, TEST_R, TEST_LEN, PRESS_ENC,
    MAX_R, PAT_BACK, LINE_START_COMP, START_SWING_COMP, END_SWING_COMP, MAX_SEG, XK, YK,
    BACK2FRONT_ANG,
    PARAM_COUNT
};

struct ParamInfo { const char* key; const char* label; const char* unit; };
extern const ParamInfo PARAM_INFO[PARAM_COUNT];

typedef std::vector<std::pair<double, double> > Table;

// Settings kept separately for every kind of strip.
const int PROFILE_FIELDS = 21;
struct Profile {
    std::string name;             // UTF-8
    double f[PROFILE_FIELDS];
};

struct Params {
    double v[PARAM_COUNT];
    std::string seq;      // slotting sequence, value of SEQ
    Table bendPos;        // bender angle (deg) -> radius (mm), positive bends
    Table bendNeg;        // same for negative bends
    Table spacing;        // radius limit (0 = anything larger) -> point spacing (mm)
    double offset;        // contour offset, mm (to the outside of the letter)
    double gap;           // extra strip fed after each piece, mm
    double spinUpMs;      // wait after switching the cutter motor on
    double holesClockwise; // 1 = run holes the other way round, slotted from the back
    int cardNo;
    double thickness, width;      // of the strip, mm; 0 = not entered
    double cutSpeed;              // cutter down through the strip, mm/min
    double cornerComp;            // extra strip per corner, mm
    double bitDiameter;           // of the router that cuts the acrylic faces, mm; 0 = corners fit as drawn
    std::vector<Profile> profiles;
    int current;                  // the profile the values above belong to

    Params();
    double operator[](ParamId id) const { return v[id]; }

    double& profileField(int i);
    static const char* profileKey(int i);
    void storeProfile();                         // values in use -> profiles[current]
    void selectProfile(int i);
    void addProfile(const std::string& name);    // copy of the values in use, becomes current
    void removeProfile(int i);                   // the last one stays

    // Bender angle, without backlash, for a radius. Clamped to the table.
    double bendAngle(double radius, bool positive) const;
    double pointSpacing(double radius) const;
    // Empty when these settings describe hardware this program can drive.
    std::string unsupported() const;
    // Non-fatal remarks about settings that are ignored.
    std::vector<std::string> warnings() const;
};

// All functions return an empty string on success, otherwise an error text.
std::string parseSysIni(const std::string& text, Params& p);
std::string parseTable(const std::string& text, Table& t);
std::string parseSpacing(const std::string& text, Table& t);
void parseFormText(const std::string& text, Params& p);

std::string saveConfig(const Params& p);
// Corrects the bend strength after a test arc: wanted radius against measured radius.
std::string applyArcResult(Params& p, double wanted, double got, bool positive);
std::string loadConfig(const std::string& text, Params& p);
