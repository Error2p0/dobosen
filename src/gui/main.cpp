// Dobosen Control - user interface.
#include "../core/geometry.h"
#include "../core/planner.h"
#include "../machine/controller.h"
#include "../machine/simcard.h"
#include "ui.h"
#include <windows.h>
#include <windowsx.h>
#include <commctrl.h>
#include <commdlg.h>
#include <shellapi.h>
#include <mmsystem.h>
#include <objidl.h>
#include <gdiplus.h>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

typedef std::wstring W;

static W wide(const std::string& s) { return W(s.begin(), s.end()); }   // program texts are plain ASCII
static W fromUtf8(const std::string& s) {
    wchar_t b[256];
    int n = MultiByteToWideChar(CP_UTF8, 0, s.data(), (int)std::min<size_t>(s.size(), 200), b, 255);
    return W(b, n);
}
static std::string toUtf8(const W& w) {
    char b[800];
    int n = WideCharToMultiByte(CP_UTF8, 0, w.data(), (int)std::min<size_t>(w.size(), 200), b, 799, 0, 0);
    return std::string(b, n);
}
static W fmt(const wchar_t* f, double a = 0, double b = 0, double c = 0) {
    wchar_t t[256];
    _snwprintf(t, 255, f, a, b, c);
    t[255] = 0;
    return t;
}
static W exeDir() {
    wchar_t p[MAX_PATH];
    GetModuleFileNameW(0, p, MAX_PATH);
    W s = p;
    return s.substr(0, s.find_last_of(L'\\') + 1);
}
static bool readFile(const W& n, std::string& out) {
    FILE* f = _wfopen(n.c_str(), L"rb");
    if (!f) return false;
    out.clear();
    char b[16384];
    size_t k;
    while ((k = fread(b, 1, sizeof b, f)) > 0) out.append(b, k);
    fclose(f);
    return true;
}
static bool writeFile(const W& n, const std::string& s) {
    FILE* f = _wfopen(n.c_str(), L"wb");
    if (!f) return false;
    bool ok = fwrite(s.data(), 1, s.size(), f) == s.size();
    return fclose(f) == 0 && ok;
}

struct RealClock : Clock {
    LARGE_INTEGER f;
    RealClock() { QueryPerformanceFrequency(&f); }
    double now() { LARGE_INTEGER t; QueryPerformanceCounter(&t); return (double)t.QuadPart / f.QuadPart; }
    void sleepMs(double ms) { Sleep(ms < 1 ? 1 : (DWORD)ms); }
};

// -------------------------------------------------------------- program state

enum {
    ID_OPEN = 100, ID_SAVETEXT, ID_EXIT, ID_SETTINGS, ID_IMPORT, ID_NOTEPAD, ID_RELOAD, ID_CALIBRATE,
    ID_BUTTONS, ID_TESTARC, ID_TESTARCR, ID_ARCRESULT, ID_SWING0, ID_SWING180, ID_HELPTEXT, ID_ABOUT,
    ID_SCALE = 200, ID_OFFSET, ID_GAP, ID_COPIES, ID_ALL, ID_NONE, ID_REVERSE, ID_NEXTSTART,
    ID_START, ID_PAUSE, ID_STOP, ID_HOME, ID_JOGF, ID_JOGB, ID_DIST, ID_FEEDBY, ID_RETRACT, ID_CLAMP,
    ID_SPINDLE, ID_ANGLE, ID_BEND, ID_TESTSLOT, ID_STRIP, ID_STRIPSET, ID_TESTS, ID_MORE,
    ID_STARTCORNER = 300, ID_STARTHERE, ID_TURN, ID_FIRST, ID_TOGGLE, ID_SHORTER
};
static const wchar_t* TITLE = L"Dobosen Control";
static HINSTANCE inst;
static HWND wnd, view;
static HMENU testMenu, moreMenu;
static Params prm;
static RealClock realClock;
static Card* card;
static Controller* ctl;
static bool simulated;
static W dir, cardInfo, cardDetails, fileName;
static FILE* logFile;
static Drawing base, drawing;          // as loaded, and scaled
static std::vector<int> chosen;        // selected contours in working order
static int current = -1;              // the contour the piece buttons act on; -1 = all selected
static Job job;
static std::vector<ControlPath> jobPaths;
static int copies = 1;
static Status shown;
static bool jobRunning, pausing;     // pausing: asked for, waiting for the step to end
static double lastFeed, encBefore;
static bool buttonsOn = true;

static void logLine(void*, const std::string& s) {
    if (!logFile) return;
    SYSTEMTIME t;
    GetLocalTime(&t);
    fprintf(logFile, "%04d-%02d-%02d %02d:%02d:%02d  %s\r\n", t.wYear, t.wMonth, t.wDay, t.wHour, t.wMinute, t.wSecond, s.c_str());
    fflush(logFile);
}
static void tell(HWND owner, const W& s, UINT icon = MB_ICONINFORMATION) {
    ui::message(owner, s, icon == MB_ICONERROR ? ui::PROBLEM : icon == MB_ICONWARNING ? ui::WARNING : ui::INFO);
}
static void info(const W& s, UINT icon = MB_ICONINFORMATION) { tell(wnd, s, icon); }
static bool ask(const W& s, const W& yes = L"Yes", const W& no = L"Cancel") { return ui::message(wnd, s, ui::QUESTION, yes, no); }
static bool post(const Command& c) {
    if (ctl->post(c)) return true;
    MessageBeep(MB_ICONWARNING);
    return false;
}

// Last resort: if this program crashes, stop the motors and leave a trace in the log.
static LONG WINAPI crashed(EXCEPTION_POINTERS* e) {
    static LONG once = 0;
    if (InterlockedExchange(&once, 1)) return EXCEPTION_CONTINUE_SEARCH;
    if (!simulated && card) {
        card->write_bit(OUT_SPINDLE, 0);
        card->reset_fifo();
        for (int a = 1; a <= 4; a++) card->sudden_stop(a);
    }
    char b[100];
    sprintf(b, "PROGRAM CRASH: exception %08lx at %p", (unsigned long)e->ExceptionRecord->ExceptionCode, e->ExceptionRecord->ExceptionAddress);
    logLine(0, b);
    return EXCEPTION_CONTINUE_SEARCH;
}

static void replan() {
    std::vector<ControlPath> one;
    jobPaths.clear();
    for (size_t i = 0; i < chosen.size(); i++) one.push_back(buildControl(drawing.contours[chosen[i]], prm));
    for (int k = 0; k < copies; k++) jobPaths.insert(jobPaths.end(), one.begin(), one.end());
    job = chosen.empty() ? Job() : planJob(jobPaths, prm);
    InvalidateRect(view, 0, FALSE);
    InvalidateRect(wnd, 0, FALSE);
}

// --------------------------------------------------------------- input dialog

static bool prompt(HWND owner, const W& title, const W& text, W& value) { return ui::prompt(owner, title, text, value); }
static bool toNumber(W s, double& d) {
    for (size_t i = 0; i < s.size(); i++) if (s[i] == L',') s[i] = L'.';
    wchar_t* e;
    d = wcstod(s.c_str(), &e);
    while (*e == L' ') e++;
    return !s.empty() && e != s.c_str() && !*e && std::isfinite(d);
}
static bool promptNumber(HWND owner, const W& title, const W& text, double& d) {
    W v = fmt(L"%.6g", d);
    while (prompt(owner, title, text, v)) {
        if (toNumber(v, d)) return true;
        tell(owner, L"Please enter a number.", MB_ICONWARNING);
    }
    return false;
}

static void rescale();
static void showProfiles() {
    std::vector<W> n;
    for (size_t i = 0; i < prm.profiles.size(); i++) n.push_back(fromUtf8(prm.profiles[i].name));
    ui::options(GetDlgItem(wnd, ID_STRIP), n, prm.current);
}

// ------------------------------------------------------------------- settings

static W configPath() { return dir + L"DobosenControl.ini"; }
static bool saveSettings() {
    if (writeFile(configPath(), saveConfig(prm))) return true;
    info(L"The settings file could not be written:\n" + configPath(), MB_ICONERROR);
    return false;
}
static bool applySettings(const Params& p, HWND owner) {
    std::string e = p.unsupported();
    if (!e.empty()) { tell(owner, wide(e), MB_ICONWARNING); return false; }
    Params n = p;
    n.storeProfile();
    Command c(CMD_PARAMS);
    c.params = n;
    if (!post(c)) { tell(owner, L"The machine is busy. Try again when it has stopped.", MB_ICONWARNING); return false; }
    bool turn = (n.holesClockwise > .5) != (prm.holesClockwise > .5);
    prm = n;
    saveSettings();
    if (turn) {
        for (size_t i = 0; i < base.contours.size(); i++) if (base.contours[i].hole) reverseContour(base.contours[i]);
        rescale();
    }
    SetDlgItemTextW(wnd, ID_OFFSET, fmt(L"%.6g", n.offset).c_str());
    SetDlgItemTextW(wnd, ID_GAP, fmt(L"%.6g", n.gap).c_str());
    showProfiles();
    replan();
    return true;
}

static std::string readGroup(const W& from, int group, int bend, Params& p) {
    std::string t, e;
    Params q = p;
    W s = from + L"SysPara\\", g = fmt(L"%.0f.ini", group), k = fmt(L"%.0f.ini", bend);
    if (!readFile(s + L"SYS_" + g, t)) return "SysPara\\SYS_n.ini was not found in this folder.";
    if (!(e = parseSysIni(t, q)).empty()) return "SYS file: " + e;
    if (!readFile(s + L"wanfubiaoP_" + k, t) || !(e = parseTable(t, q.bendPos)).empty()) return "Bend table P: " + e;
    if (!readFile(s + L"wanfubiaoN_" + k, t) || !(e = parseTable(t, q.bendNeg)).empty()) return "Bend table N: " + e;
    if (readFile(s + L"pfjj_" + k, t) && !(e = parseSpacing(t, q.spacing)).empty()) return "Spacing table: " + e;
    if (readFile(s + L"formtext_" + g, t) || readFile(from + L"formtext.ini", t)) parseFormText(t, q);
    if (!(e = q.unsupported()).empty()) return e;
    p = q;
    return "";
}
// Reads SysPara\... of the original program. On this machine its group 1 is flat strip and group 2
// strip with a folded edge; the names in ParaGroup.ini (GB2312) are checked before relying on that.
static std::string importOriginal(const W& from, Params& p, W& what) {
    int group = 0, bend = 0;
    bool named = false;
    std::string t;
    if (readFile(from + L"ParaGroup.ini", t)) {
        std::vector<std::string> l(1);
        for (size_t i = 0; i < t.size(); i++) if (t[i] == '\n') l.push_back(""); else if (t[i] != '\r') l.back() += t[i];
        l.resize(12);
        group = atoi(l[0].c_str()) - 1;
        bend = atoi(l[11].c_str()) - 1;
        named = l[1] == "\xC6\xBD\xB0\xE5" && l[2] == "\xB1\xDF\xB4\xF8";
    }
    if (group < 0 || group > 9) group = 0;
    if (bend < 0 || bend > 9) bend = 0;
    Params q = p;
    std::string e;
    Params edged = p;
    if (!(e = readGroup(from, named ? 0 : group, bend, q)).empty() || !(e = readGroup(from, named ? 1 : group, bend, edged)).empty()) return e;
    q.cutSpeed = edged.cutSpeed = q[Z_AUTOV];
    q.profiles.clear();
    q.current = 0;
    q.storeProfile();
    q.profiles[0].name = "Flat strip";
    edged.profiles = q.profiles;
    edged.current = 0;
    edged.storeProfile();
    q.profiles.push_back(edged.profiles[0]);
    q.profiles[1].name = "Folded edge strip";
    what = named ? fmt(L"flat strip: group 1, folded edge: group 2, bend table %.0f", bend + 1)
                 : fmt(L"parameter group %.0f for both kinds of strip, bend table %.0f", group + 1, bend + 1);
    p = q;
    return "";
}

struct Extra { const wchar_t* label; const wchar_t* unit; double Params::*field; };
static const Extra EXTRA[] = {
    {L"Extra feed between pieces", L"mm", &Params::gap},
    {L"Cutter motor spin-up time", L"ms", &Params::spinUpMs}};
static const int EXTRAS = 2;
static Params edited;
static HWND setList;
static HWND setWindow;

static W settingValue(int i) {
    if (i < EXTRAS) return fmt(L"%.10g", edited.*EXTRA[i].field);
    i -= EXTRAS;
    return i == SEQ ? wide(edited.seq) : fmt(L"%.10g", edited.v[i]);
}
static void editSetting(HWND h, int i) {
    if (i < 0) return;
    W label = i < EXTRAS ? W(EXTRA[i].label) : wide(PARAM_INFO[i - EXTRAS].label);
    W unit = i < EXTRAS ? W(EXTRA[i].unit) : wide(PARAM_INFO[i - EXTRAS].unit);
    if (i - EXTRAS == SEQ) {
        W v = wide(edited.seq);
        if (prompt(h, L"Setting", label, v)) edited.seq = std::string(v.begin(), v.end());
    } else {
        double d = i < EXTRAS ? edited.*EXTRA[i].field : edited.v[i - EXTRAS];
        if (!promptNumber(h, L"Setting", label + (unit.empty() ? L"" : L"  [" + unit + L"]"), d)) return;
        if (i < EXTRAS) edited.*EXTRA[i].field = d; else edited.v[i - EXTRAS] = d;
    }
    W v = settingValue(i);
    ListView_SetItemText(setList, i, 1, (wchar_t*)v.c_str());
}
static bool settingsCommand(int id, int code) {
    if (id == 5 && code == (int)NM_DBLCLK) editSetting(setWindow, ListView_GetNextItem(setList, -1, LVNI_SELECTED));
    else if (id == 3 && code == 0) {
        int i = ListView_GetNextItem(setList, -1, LVNI_SELECTED);
        if (i < 0) tell(setWindow, L"Select a line first."); else editSetting(setWindow, i);
    } else if (id == IDOK && code == 0) { if (applySettings(edited, setWindow)) ui::done(); }
    else return false;
    return true;
}
static void settingsPaint(HDC d, const RECT& r) {
    RECT q = {24, 14, r.right - 24, 38};
    ui::text(d, L"All machine settings", q, ui::title, ui::INK);
    RECT u = {24, 38, r.right - 24, 58};
    ui::text(d, L"For experts. Double-click a line to change it. Wrong values can damage the machine.", u, ui::small_, ui::MUTED);
    RECT f = {0, r.bottom - 62, r.right, r.bottom};
    HBRUSH b = CreateSolidBrush(ui::PAGE);
    FillRect(d, &f, b);
    DeleteObject(b);
}
static void settingsDialog() {
    edited = prm;
    const int w = 700, h = 620;
    setWindow = ui::dialog(wnd, L"Machine settings", w, h, settingsCommand, settingsPaint);
    setList = CreateWindowExW(0, WC_LISTVIEWW, L"", WS_CHILD | WS_VISIBLE | WS_TABSTOP | WS_BORDER | LVS_REPORT | LVS_SINGLESEL | LVS_SHOWSELALWAYS | LVS_NOSORTHEADER,
                              24, 68, w - 48, h - 146, setWindow, (HMENU)5, inst, 0);
    SendMessageW(setList, WM_SETFONT, (WPARAM)ui::body, 0);
    ListView_SetExtendedListViewStyle(setList, LVS_EX_FULLROWSELECT | LVS_EX_DOUBLEBUFFER);
    typedef HRESULT(WINAPI * Theme)(HWND, LPCWSTR, LPCWSTR);
    static HMODULE ux = LoadLibraryW(L"uxtheme.dll");
    if (Theme t = ux ? (Theme)(void*)GetProcAddress(ux, "SetWindowTheme") : 0) t(setList, L"explorer", 0);
    const wchar_t* cols[] = {L"Setting", L"Value", L"Unit"};
    int widths[] = {380, 150, 90};
    for (int i = 0; i < 3; i++) {
        LVCOLUMNW c = {};
        c.mask = LVCF_TEXT | LVCF_WIDTH; c.pszText = (wchar_t*)cols[i]; c.cx = widths[i];
        SendMessageW(setList, LVM_INSERTCOLUMNW, i, (LPARAM)&c);
    }
    for (int i = 0; i < PARAM_COUNT + EXTRAS; i++) {
        W a = i < EXTRAS ? W(EXTRA[i].label) : wide(PARAM_INFO[i - EXTRAS].label), v = settingValue(i);
        W u = i < EXTRAS ? W(EXTRA[i].unit) : wide(PARAM_INFO[i - EXTRAS].unit);
        LVITEMW it = {};
        it.mask = LVIF_TEXT; it.iItem = i; it.pszText = (wchar_t*)a.c_str();
        SendMessageW(setList, LVM_INSERTITEMW, 0, (LPARAM)&it);
        ListView_SetItemText(setList, i, 1, (wchar_t*)v.c_str());
        ListView_SetItemText(setList, i, 2, (wchar_t*)u.c_str());
    }
    ui::button(setWindow, L"Change...", 3, 24, h - 48, 110, 34, ui::NORMAL, ui::PAGE);
    ui::button(setWindow, L"Save", IDOK, w - 24 - 224, h - 48, 107, 34, ui::PRIMARY, ui::PAGE, ui::strong);
    ui::button(setWindow, L"Cancel", IDCANCEL, w - 24 - 107, h - 48, 107, 34, ui::NORMAL, ui::PAGE);
    ui::run(setWindow);
}

// Everyday settings of the selected strip.
enum { F_NAME = 20, F_THICK, F_WIDTH, F_POSITION, F_OFFSET, F_CORNER, F_FEED, F_TRAVEL, F_CUTSPEED, F_PASSES, F_SLOTANG, F_SWING,
       F_SWINGMAX, F_INSIDE, F_HOLES, F_LEFT, F_RIGHT, F_BIT, F_NEW, F_DELETE };
static HWND sd;
static Params sdp;

static void sdSet(int id, double d) { SetDlgItemTextW(sd, id, fmt(L"%.5g", d).c_str()); }
static int sdSel(int id) { return ui::selected(GetDlgItem(sd, id)); }
static void sdPick(int id, int i) { ui::select(GetDlgItem(sd, id), i); }
static void sdFill() {
    const Params& p = sdp;
    SetDlgItemTextW(sd, F_NAME, fromUtf8(p.profiles[p.current].name).c_str());
    sdSet(F_THICK, p.thickness); sdSet(F_WIDTH, p.width); sdSet(F_OFFSET, p.offset); sdSet(F_CORNER, p.cornerComp); sdSet(F_BIT, p.bitDiameter);
    sdSet(F_FEED, p[X_AUTOV]); sdSet(F_TRAVEL, p[DOWN_STROKE]); sdSet(F_CUTSPEED, p.cutSpeed); sdSet(F_PASSES, p[TIMES]);
    sdSet(F_SLOTANG, p[SLOT_ANG]); sdSet(F_SWINGMAX, p[FSWING_MAX] > 0 ? p[FSWING_MAX] : 14.5);
    sdSet(F_LEFT, p[K_POSCONT] * 100); sdSet(F_RIGHT, p[K_NEGCONT] * 100);
    ui::setOn(GetDlgItem(sd, F_SWING), p[FSWING_MODE] < .5 && p[FSWING_MAX] > 0);
    sdPick(F_POSITION, 0);
    sdPick(F_INSIDE, p[SLOT_CTL] > .5 ? 1 : 0);
    sdPick(F_HOLES, p.holesClockwise > .5 ? 1 : 0);
}
// Takes one number from the window; complains and returns false when it makes no sense.
static bool sdGet(int id, const wchar_t* name, double lo, double hi, double& out) {
    wchar_t b[64];
    GetDlgItemTextW(sd, id, b, 64);
    double d;
    if (toNumber(b, d) && d >= lo && d <= hi) { out = d; return true; }
    tell(sd, W(name) + fmt(L": please enter a value from %.4g to %.4g.", lo, hi), MB_ICONWARNING);
    SetFocus(GetDlgItem(sd, id));
    return false;
}
static bool sdRead() {
    Params p = sdp;
    double left, right, max, travel;
    if (!sdGet(F_THICK, L"Thickness", 0, 5, p.thickness) || !sdGet(F_WIDTH, L"Width", 0, 200, p.width) ||
        !sdGet(F_OFFSET, L"Offset", -10, 10, p.offset) || !sdGet(F_CORNER, L"Extra length per corner", -5, 5, p.cornerComp) ||
        !sdGet(F_BIT, L"Plexi router bit", 0, 50, p.bitDiameter) || !sdGet(F_FEED, L"Feed speed", 300, 12000, p.v[X_AUTOV]) || !sdGet(F_TRAVEL, L"Cutter travel", 10, 185, travel) ||
        !sdGet(F_CUTSPEED, L"Cutting speed", 300, 30000, p.cutSpeed) || !sdGet(F_PASSES, L"Passes", 1, 5, p.v[TIMES]) ||
        !sdGet(F_SLOTANG, L"Slot corners sharper than", 5, 60, p.v[SLOT_ANG]) || !sdGet(F_SWINGMAX, L"Largest swing", 0, 30, max) ||
        !sdGet(F_LEFT, L"Left bends", 50, 150, left) || !sdGet(F_RIGHT, L"Right bends", 50, 150, right)) return false;
    p.v[TIMES] = std::floor(p[TIMES] + .5);
    p.v[DOWN_STROKE] = p.v[BACK_DOWN_STROKE] = travel;
    bool swing = ui::isOn(GetDlgItem(sd, F_SWING));
    p.v[FSWING_MODE] = swing ? 0 : 1;
    if (swing) p.v[FSWING_MAX] = max;
    p.v[SLOT_CTL] = sdSel(F_INSIDE) == 1;
    p.holesClockwise = sdSel(F_HOLES) == 1;
    // Tapped (tight) bends keep their relation to the others.
    p.v[K_POSPAT] *= left / 100 / p[K_POSCONT]; p.v[K_POSCONT] = left / 100;
    p.v[K_NEGPAT] *= right / 100 / p[K_NEGCONT]; p.v[K_NEGCONT] = right / 100;
    wchar_t b[128];
    GetDlgItemTextW(sd, F_NAME, b, 60);
    std::string n = toUtf8(b);
    p.profiles[p.current].name = n.empty() ? "Strip" : n;
    std::string e = p.unsupported();
    if (!e.empty()) { tell(sd, wide(e), MB_ICONWARNING); return false; }
    p.storeProfile();
    sdp = p;
    return true;
}
static bool stripCommand(int id, int code) {
    if (id == F_POSITION && code == CBN_SELCHANGE) {
        int k = sdSel(F_POSITION);
        double t = 0;
        if (k > 0 && k != 2 && !sdGet(F_THICK, L"Thickness", 0.1, 5, t)) sdPick(F_POSITION, 0);
        else if (k > 0) sdSet(F_OFFSET, k == 1 ? t / 2 : k == 2 ? 0 : -t / 2);
        return true;
    }
    if (code) return false;
    if (id == IDOK) { if (sdRead() && applySettings(sdp, sd)) ui::done(); }
    else if (id == F_NEW) {
        W n = L"New strip";
        if (sdRead() && prompt(sd, L"New strip", L"Name of the new strip, for example \"Flat 0.8 x 80\".\nIt starts as a copy of the present one.", n) && !n.empty()) {
            sdp.addProfile(toUtf8(n));
            sdFill();
        }
    } else if (id == F_DELETE) {
        if (sdp.profiles.size() < 2) tell(sd, L"The last strip cannot be deleted.");
        else if (ui::message(sd, L"Delete \"" + fromUtf8(sdp.profiles[sdp.current].name) + L"\"?", ui::QUESTION, L"Delete", L"Cancel")) {
            sdp.removeProfile(sdp.current);
            sdFill();
        }
    } else return false;
    return true;
}
struct Row { int col, y, id; const wchar_t* label; const wchar_t* unit; };
static const Row ROWS[] = {
    {0, 100, F_THICK, L"Thickness", L"mm"}, {0, 138, F_WIDTH, L"Width (letter depth)", L"mm"},
    {0, 214, F_OFFSET, L"Offset from the line", L"mm"}, {0, 252, F_CORNER, L"Extra length per corner", L"mm"},
    {0, 290, F_FEED, L"Feed speed", L"mm/min"},
    {1, 100, F_TRAVEL, L"Cutter travel (down)", L"mm"}, {1, 138, F_CUTSPEED, L"Cutting speed (down)", L"mm/min"},
    {1, 176, F_PASSES, L"Passes per slot", L""}, {1, 214, F_SLOTANG, L"Slot corners sharper than", L"deg"},
    {1, 290, F_SWINGMAX, L"Largest swing", L"deg"},
    {1, 404, F_BIT, L"Plexi router bit", L"mm"},
    {0, 378, F_LEFT, L"Left bends", L"%"}, {0, 416, F_RIGHT, L"Right bends", L"%"}};
static const int COLX[] = {24, 392};
static void stripPaint(HDC d, const RECT& r) {
    RECT f = {0, r.bottom - 62, r.right, r.bottom}, l = {368, 74, 369, 474}, h = {24, 340, 344, 341};
    HBRUSH b = CreateSolidBrush(ui::PAGE), n = CreateSolidBrush(ui::LINE);
    FillRect(d, &f, b); FillRect(d, &l, n); FillRect(d, &h, n);
    DeleteObject(b); DeleteObject(n);
    RECT note = {24, 488, r.right - 24, r.bottom - 74};
    ui::round(d, note, 8, ui::AMBER_SOFT, ui::AMBER_SOFT);
    const struct { int x, y; const wchar_t* t; } heads[] = {{24, 72, L"Material"}, {392, 72, L"Slots"}, {24, 350, L"Bend strength"}};
    for (int i = 0; i < 3; i++) { RECT q = {heads[i].x, heads[i].y, heads[i].x + 300, heads[i].y + 22}; ui::text(d, heads[i].t, q, ui::strong, ui::GREEN); }
    for (size_t i = 0; i < sizeof ROWS / sizeof ROWS[0]; i++) {
        RECT q = {COLX[ROWS[i].col], ROWS[i].y, COLX[ROWS[i].col] + 176, ROWS[i].y + 32}, u = {q.left + 268, q.top, q.left + 330, q.bottom};
        ui::text(d, ROWS[i].label, q, ui::body, ui::INK);
        ui::text(d, ROWS[i].unit, u, ui::small_, ui::MUTED);
    }
    const struct { int x, y; const wchar_t* t; } more[] = {{24, 16, L"Strip"}, {24, 176, L"Strip lies"}, {392, 328, L"Inside corners"}, {392, 366, L"Holes run"}};
    for (int i = 0; i < 4; i++) { RECT q = {more[i].x, more[i].y, more[i].x + 110, more[i].y + 32}; ui::text(d, more[i].t, q, i ? ui::body : ui::strong, ui::INK); }
    RECT hint = {392, 441, r.right - 24, 475};
    ui::text(d, L"Diameter of the round bit that cuts the plexi. Inside corners are made shorter to fit its rounding. 0 = off.", hint, ui::small_, ui::MUTED, DT_WORDBREAK);
    RECT t = {38, 496, r.right - 38, 516}, c = {38, 516, r.right - 38, r.bottom - 76};
    ui::text(d, L"Cut depth is set by hand on the cutter", t, ui::strong, ui::AMBER);
    ui::text(d, L"This machine has no motor for it. Adjust it for every thickness: cut a test slot, fold it, adjust again. A thin skin must remain that folds without breaking.",
             c, ui::small_, ui::INK, DT_WORDBREAK);
}
static std::vector<W> list(const wchar_t* a, const wchar_t* b, const wchar_t* c = 0, const wchar_t* d = 0) {
    std::vector<W> v;
    const wchar_t* p[] = {a, b, c, d};
    for (int i = 0; i < 4; i++) if (p[i]) v.push_back(p[i]);
    return v;
}
static void stripDialog() {
    sdp = prm;
    sdp.storeProfile();
    const int w = 744, h = 632;
    sd = ui::dialog(wnd, L"Strip and cut settings", w, h, stripCommand, stripPaint);
    ui::edit(sd, L"", F_NAME, 78, 16, 266, 32);
    ui::button(sd, L"New strip...", F_NEW, 392, 16, 158, 32);
    ui::button(sd, L"Delete this strip", F_DELETE, 562, 16, 158, 32);
    for (size_t i = 0; i < sizeof ROWS / sizeof ROWS[0]; i++) {
        ui::edit(sd, L"", ROWS[i].id, COLX[ROWS[i].col] + 176, ROWS[i].y, 84, 32);
        if (ROWS[i].id == F_WIDTH)
            ui::options(ui::button(sd, L"", F_POSITION, 116, 176, 228, 32, ui::PICK),
                        list(L"as the offset below says", L"outside the drawn line", L"centred on the line", L"inside the drawn line"), 0);
        if (ROWS[i].id == F_SLOTANG) ui::button(sd, L"Swing the cutter to open sharp corners", F_SWING, 392, 252, 328, 32, ui::SWITCH);
        if (ROWS[i].id == F_SWINGMAX) {
            ui::options(ui::button(sd, L"", F_INSIDE, 500, 328, 220, 32, ui::PICK), list(L"from the back (180 deg)", L"from the front"), 0);
            ui::options(ui::button(sd, L"", F_HOLES, 500, 366, 220, 32, ui::PICK), list(L"like outlines", L"the other way round"), 0);
        }
    }
    ui::button(sd, L"Save", IDOK, w - 24 - 224, h - 48, 107, 34, ui::PRIMARY, ui::PAGE, ui::strong);
    ui::button(sd, L"Cancel", IDCANCEL, w - 24 - 107, h - 48, 107, 34, ui::NORMAL, ui::PAGE);
    sdFill();
    SetFocus(GetDlgItem(sd, F_THICK));
    ui::run(sd);
}

// ------------------------------------------------------------- drawing window

static double vs = 1, vx, vy;          // view scale and origin
static POINT toView(Pt p) { POINT r = {(LONG)std::lround(vx + p.x * vs), (LONG)std::lround(vy - p.y * vs)}; return r; }
static const int STRIP_H = 84;

static void fitView(const RECT& r) {
    double x0 = 1e18, y0 = 1e18, x1 = -1e18, y1 = -1e18;
    for (size_t i = 0; i < drawing.contours.size(); i++)
        for (size_t k = 0; k < drawing.contours[i].pts.size(); k++) {
            Pt p = drawing.contours[i].pts[k];
            x0 = std::min(x0, p.x); x1 = std::max(x1, p.x); y0 = std::min(y0, p.y); y1 = std::max(y1, p.y);
        }
    if (x1 < x0) return;
    double w = r.right - 90, h = r.bottom - STRIP_H - 90;
    vs = std::min(w / std::max(1., x1 - x0), h / std::max(1., y1 - y0));
    vx = r.right / 2.0 - (x0 + x1) / 2 * vs;
    vy = (r.bottom - STRIP_H) / 2.0 + (y0 + y1) / 2 * vs;
}
static const COLORREF C_FRONT = RGB(206, 58, 52), C_BACK = RGB(136, 66, 176);
static Gdiplus::Color shade(COLORREF c, int a = 255) { return Gdiplus::Color((BYTE)a, GetRValue(c), GetGValue(c), GetBValue(c)); }

// Points for drawing; steps smaller than a pixel are left out.
static void screen(const std::vector<Pt>& p, bool closed, std::vector<Gdiplus::PointF>& out) {
    out.clear();
    for (size_t i = 0; i < p.size(); i++) {
        Gdiplus::PointF q((float)(vx + p[i].x * vs), (float)(vy - p[i].y * vs));
        if (out.empty() || i + 1 == p.size() || std::fabs(q.X - out.back().X) + std::fabs(q.Y - out.back().Y) > .8f) out.push_back(q);
    }
    if (closed && !out.empty()) out.push_back(out[0]);
}
static void stroke(Gdiplus::Graphics& g, const std::vector<Gdiplus::PointF>& p, float w, COLORREF c) {
    if (p.size() < 2) return;
    Gdiplus::Pen n(shade(c), w);
    n.SetLineJoin(Gdiplus::LineJoinRound);
    n.SetStartCap(Gdiplus::LineCapRound);
    n.SetEndCap(Gdiplus::LineCapRound);
    g.DrawLines(&n, &p[0], (INT)p.size());
}
static void grid(HDC d, const RECT& a) {
    static const double steps[] = {1, 2, 5, 10, 20, 50, 100, 200, 500, 1000, 2000, 5000};
    double st = steps[11];
    for (int i = 0; i < 12; i++) if (steps[i] * vs >= 26) { st = steps[i]; break; }
    HPEN n = CreatePen(PS_SOLID, 1, RGB(240, 244, 242));
    HGDIOBJ o = SelectObject(d, n);
    for (double x = std::ceil(-vx / vs / st) * st; vx + x * vs < a.right; x += st) { int p = (int)std::lround(vx + x * vs); MoveToEx(d, p, 0, 0); LineTo(d, p, a.bottom); }
    for (double y = std::ceil((vy - a.bottom) / vs / st) * st; vy - y * vs > 0; y += st) { int p = (int)std::lround(vy - y * vs); MoveToEx(d, 0, p, 0); LineTo(d, a.right, p); }
    SelectObject(d, o);
    DeleteObject(n);
    // Scale bar.
    int w = (int)std::lround(st * vs), x = a.right - 20 - w, y = a.bottom - 14;
    HBRUSH b = CreateSolidBrush(ui::MUTED);
    RECT l = {x, y, x + w, y + 2}, u = {x, y - 4, x + 1, y + 2}, v = {x + w - 1, y - 4, x + w, y + 2}, t = {x - 60, y - 22, x + w + 60, y - 5};
    FillRect(d, &l, b); FillRect(d, &u, b); FillRect(d, &v, b);
    DeleteObject(b);
    ui::text(d, fmt(L"%.0f mm", st), t, ui::small_, ui::MUTED, DT_CENTER | DT_BOTTOM | DT_SINGLELINE);
}
static void paintStrip(HDC d, const RECT& r, double feed) {
    const int top = r.bottom - STRIP_H, y = top + 38, x0 = 20, x1 = r.right - 20;
    RECT a = {0, top, r.right, r.bottom}, e = {0, top, r.right, top + 1};
    HBRUSH b = CreateSolidBrush(RGB(250, 251, 250)), n = CreateSolidBrush(ui::LINE);
    FillRect(d, &a, b); FillRect(d, &e, n);
    DeleteObject(b); DeleteObject(n);
    int x = x0;
    RECT h = {x, top + 8, x + 200, top + 28};
    ui::text(d, L"Strip", h, ui::strong, ui::INK);
    x += ui::width(d, L"Strip", ui::strong) + 18;
    const struct { const wchar_t* t; COLORREF c; } key[] = {{L"slot from the front", C_FRONT}, {L"slot from the back", C_BACK}, {L"cutter", ui::GREEN}, {L"bender", ui::INK}};
    for (int i = 0; i < 4; i++) {
        ui::circle(d, x + 4, top + 18.5, 4, key[i].c);
        RECT q = {x + 13, top + 8, x + 200, top + 28};
        ui::text(d, key[i].t, q, ui::small_, ui::MUTED);
        x += 13 + ui::width(d, key[i].t, ui::small_) + 16;
    }
    RECT bar = {x0, y, x1, y + 30};
    ui::round(d, bar, 5, RGB(234, 239, 236), RGB(234, 239, 236));
    if (job.pieceStart.empty() || job.stripLength <= 0) return;
    double s = (x1 - x0) / (job.stripLength + prm[BEND_DIST] + prm.gap);
    for (size_t k = 0; k < job.pieceStart.size(); k++) {
        RECT q = {(LONG)(x0 + job.pieceStart[k] * s), y, (LONG)(x0 + (job.pieceStart[k] + job.pieceLength[k]) * s), y + 30};
        ui::round(d, q, 4, RGB(196, 217, 238), RGB(158, 188, 220));
        if (q.right - q.left > 26) ui::text(d, fmt(L"%.0f", k + 1.), q, ui::strong, ui::BLUE, DT_CENTER | DT_VCENTER | DT_SINGLELINE);
    }
    for (size_t i = 0; i < job.slots.size(); i++) {
        int p = (int)(x0 + job.slots[i].x * s);
        RECT q = {p - 1, y - 2, p + 1, y + 32};
        HBRUSH c = CreateSolidBrush(job.slots[i].back ? C_BACK : C_FRONT);
        FillRect(d, &q, c);
        DeleteObject(c);
    }
    for (int k = 0; feed >= 0 && k < 2; k++) {
        double at = k ? feed : feed - prm[BEND_DIST];
        if (at < 0) continue;
        int p = (int)(x0 + at * s);
        RECT q = {p - 2, y - 5, p + 2, y + 35};
        ui::round(d, q, 2, k ? ui::GREEN : ui::INK, k ? ui::GREEN : ui::INK);
    }
}
static void paintHandles(HDC d, const RECT& r);
static POINT arrowEnd(const Contour& c, double len);
static void paintView(HDC d, const RECT& r) {
    using namespace Gdiplus;
    FillRect(d, &r, (HBRUSH)GetStockObject(WHITE_BRUSH));
    SetBkMode(d, TRANSPARENT);
    if (drawing.contours.empty()) {
        RECT box = {r.right / 2 - 190, r.bottom / 2 - 80, r.right / 2 + 190, r.bottom / 2 + 80};
        ui::round(d, box, 12, RGB(248, 250, 249), ui::LINE);
        RECT a = {box.left, box.top + 42, box.right, box.top + 76}, b = {box.left, box.top + 78, box.right, box.top + 102};
        ui::text(d, L"Drop a drawing here", a, ui::large, ui::INK, DT_CENTER | DT_VCENTER | DT_SINGLELINE);
        ui::text(d, L"DXF or PLT - or press Open drawing", b, ui::body, ui::MUTED, DT_CENTER | DT_VCENTER | DT_SINGLELINE);
        return;
    }
    fitView(r);
    RECT area = {0, 0, r.right, r.bottom - STRIP_H};
    grid(d, area);
    const double feed = jobRunning ? shown.feed : -1;
    {
        Graphics g(d);
        g.SetSmoothingMode(SmoothingModeAntiAlias);
        std::vector<PointF> p;
        GraphicsPath body(FillModeAlternate);
        for (size_t i = 0; i < drawing.contours.size(); i++) {
            if (!drawing.contours[i].closed) continue;
            screen(drawing.contours[i].pts, false, p);
            if (p.size() > 2) body.AddPolygon(&p[0], (INT)p.size());
        }
        SolidBrush fill(shade(RGB(226, 234, 230), 150));
        g.FillPath(&fill, &body);
        for (int pass = 0; pass < 2; pass++)
            for (size_t i = 0; i < drawing.contours.size(); i++) {
                bool sel = std::find(chosen.begin(), chosen.end(), (int)i) != chosen.end();
                if (sel != (pass == 1)) continue;
                screen(drawing.contours[i].pts, drawing.contours[i].closed, p);
                stroke(g, p, sel ? ((int)i == current && !jobRunning && chosen.size() > 1 ? 3.6f : 2.4f) : 1.3f, sel ? ui::BLUE : RGB(150, 163, 160));
            }
        for (size_t k = 0; k < jobPaths.size() && k < job.pieceStart.size() && feed >= 0; k++) {   // already past the cutter
            if (feed <= job.pieceStart[k]) continue;
            const ControlPath& c = jobPaths[k];
            double todo = (feed - job.pieceStart[k]) / job.pieceLength[k], total = 0, done = 0;
            for (size_t i = 1; i < c.pts.size(); i++) total += dist(c.pts[i - 1].p, c.pts[i].p);
            std::vector<Pt> q(1, c.pts[0].p);
            for (size_t i = 1; i < c.pts.size() && done < todo * total; i++) { done += dist(c.pts[i - 1].p, c.pts[i].p); q.push_back(c.pts[i].p); }
            screen(q, false, p);
            stroke(g, p, 4.6f, ui::GREEN);
        }
    }
    for (size_t k = 0; k < jobPaths.size() && k < job.pieceStart.size() && k < chosen.size(); k++) {
        const ControlPath& c = jobPaths[k];
        for (size_t i = 1; i + 1 < c.pts.size(); i++) {
            if (!c.pts[i].corner) continue;
            POINT q = toView(c.pts[i].p);
            ui::circle(d, q.x, q.y, 6, RGB(255, 255, 255));
            ui::circle(d, q.x, q.y, 4.5, turnDeg(c.pts[i - 1].p, c.pts[i].p, c.pts[i + 1].p) < 0 ? C_BACK : C_FRONT);
        }
        for (size_t i = 0; i + 1 < c.pts.size(); i++) {   // what is left out at a corner
            if (c.pts[i].shorter < .005) continue;
            POINT q = toView(c.pts[i].p);
            const W t = fmt(L"-%.1f", c.pts[i].shorter);
            const int w = ui::width(d, t, ui::small_) + 12;
            // Between the two edges of the corner, further out where they run close together.
            Pt n = c.pts[i + 1].p, o = i ? c.pts[i - 1].p : c.pts[c.pts.size() - 2].p, m = c.pts[i].p;
            double l1 = std::max(1e-9, dist(n, m)), l2 = std::max(1e-9, dist(o, m));
            double vx1 = (n.x - m.x) / l1 + (o.x - m.x) / l2, vy1 = -((n.y - m.y) / l1 + (o.y - m.y) / l2), vl = std::max(.05, std::sqrt(vx1 * vx1 + vy1 * vy1));
            const double away = std::max(1., std::min(2.2, .71 / std::sqrt(std::max(.05, 1 - vl * vl / 4))));
            int x = (int)(q.x + vx1 / vl * away * (14 + w / 2)) - w / 2, y = (int)(q.y + vy1 / vl * away * 24) - 9;
            RECT b = {x, y, x + w, y + 18};
            ui::round(d, b, 5, ui::AMBER_SOFT, ui::AMBER);
            ui::text(d, t, b, ui::small_, ui::AMBER, DT_CENTER | DT_VCENTER | DT_SINGLELINE);
        }
        // Start point with the working order, and the direction.
        const Contour& whole = drawing.contours[chosen[k]];
        POINT a = toView(whole.pts[0]), e = arrowEnd(whole, 100);
        double dx = (e.x - a.x) / 100., dy = (e.y - a.y) / 100.;
        {
            Graphics g(d);
            g.SetSmoothingMode(SmoothingModeAntiAlias);
            PointF t[3] = {PointF((float)(a.x + dx * 36), (float)(a.y + dy * 36)), PointF((float)(a.x + dx * 20 - dy * 9), (float)(a.y + dy * 20 + dx * 9)),
                           PointF((float)(a.x + dx * 20 + dy * 9), (float)(a.y + dy * 20 - dx * 9))};
            SolidBrush f(shade(ui::GREEN));
            g.FillPolygon(&f, t, 3);
        }
        ui::circle(d, a.x, a.y, 13, RGB(255, 255, 255));
        ui::circle(d, a.x, a.y, 11.5, ui::GREEN);
        RECT q = {a.x - 14, a.y - 12, a.x + 15, a.y + 12};
        ui::text(d, fmt(L"%.0f", k + 1.), q, ui::strong, RGB(255, 255, 255), DT_CENTER | DT_VCENTER | DT_SINGLELINE);
    }
    if (chosen.empty()) {
        const W t = L"Click the contours you want to make";
        int w = ui::width(d, t, ui::strong) + 32;
        RECT q = {r.right / 2 - w / 2, 14, r.right / 2 + w / 2, 46};
        ui::round(d, q, 16, ui::INK, ui::INK);
        ui::text(d, t, q, ui::strong, RGB(255, 255, 255), DT_CENTER | DT_VCENTER | DT_SINGLELINE);
    }
    else if (!jobRunning) paintHandles(d, r);
    paintStrip(d, r, feed);
}

// The contour under the mouse, and where on it: after point edge, at fraction part.
static int hitContour(int mx, int my, size_t* edge = 0, double* part = 0) {
    double best = 12;
    int hit = -1;
    for (size_t i = 0; i < drawing.contours.size(); i++) {
        const std::vector<Pt>& p = drawing.contours[i].pts;
        size_t n = p.size(), segs = drawing.contours[i].closed ? n : n - 1;
        for (size_t k = 0; k < segs; k++) {
            POINT a = toView(p[k]), b = toView(p[(k + 1) % n]);
            double ux = b.x - a.x, uy = b.y - a.y, q = ux * ux + uy * uy;
            double t = q > 0 ? std::max(0., std::min(1., ((mx - a.x) * ux + (my - a.y) * uy) / q)) : 0;
            double e = std::sqrt(std::pow(a.x + ux * t - mx, 2) + std::pow(a.y + uy * t - my, 2));
            if (e < best) { best = e; hit = (int)i; if (edge) *edge = k; if (part) *part = t; }
        }
    }
    return hit;
}
static double scaleNow = 1;
static void rescale() {
    drawing = base;
    scaleDrawing(drawing, scaleNow, scaleNow);
}
static bool editable() {
    if (!jobRunning && (shown.state == ST_IDLE || shown.state == ST_FAULT)) return true;
    MessageBeep(MB_ICONWARNING);
    return false;
}
static bool isCorner(const Contour& c, size_t i) {
    size_t n = c.pts.size();
    return c.closed && std::fabs(turnDeg(c.pts[(i + n - 1) % n], c.pts[i], c.pts[(i + 1) % n])) >= prm[SLOT_ANG];
}

// Start and direction are changed in the unscaled drawing, so that they survive rescaling.
static void turnRound(int i) { reverseContour(base.contours[i]); rescale(); replan(); }
static void startAt(int i, size_t point) { setStart(base.contours[i], point); rescale(); replan(); }
static void choose(int i) { if (std::find(chosen.begin(), chosen.end(), i) == chosen.end()) chosen.push_back(i); }

// Handles of the selected pieces: the green number turns the direction round, a corner becomes the start.
struct Handle {
    enum Kind { NONE, NUMBER, CORNER } kind;
    int contour;
    size_t point;
    Handle() : kind(NONE), contour(-1), point(0) {}
};
static Handle hover;
static POINT arrowEnd(const Contour& c, double len) {   // along the first pixels of the contour
    POINT a = toView(c.pts[0]);
    for (size_t k = 1; k < c.pts.size(); k++) {
        POINT b = toView(c.pts[k]);
        double dx = b.x - a.x, dy = b.y - a.y, l = std::sqrt(dx * dx + dy * dy);
        if (l >= 12 || k + 1 == c.pts.size()) {
            if (l < 1) { dx = 1; dy = 0; l = 1; }
            POINT e = {(LONG)std::lround(a.x + dx / l * len), (LONG)std::lround(a.y + dy / l * len)};
            return e;
        }
    }
    return a;
}
static Handle handleAt(int mx, int my) {
    Handle h;
    double best = 15;
    for (size_t k = 0; k < chosen.size(); k++) {
        const Contour& c = drawing.contours[chosen[k]];
        POINT a = toView(c.pts[0]), b = arrowEnd(c, 28);
        double e = std::min(std::sqrt(std::pow(a.x - mx, 2.) + std::pow(a.y - my, 2.)), std::sqrt(std::pow(b.x - mx, 2.) + std::pow(b.y - my, 2.)) + 4);
        if (e < best) { best = e; h.kind = Handle::NUMBER; h.contour = chosen[k]; h.point = 0; }
    }
    if (h.kind != Handle::NONE) return h;
    best = 11;
    for (size_t k = 0; k < chosen.size(); k++) {
        const Contour& c = drawing.contours[chosen[k]];
        for (size_t i = 1; i < c.pts.size(); i++) {
            POINT q = toView(c.pts[i]);
            double e = std::sqrt(std::pow(q.x - mx, 2.) + std::pow(q.y - my, 2.));
            if (e < best && isCorner(c, i)) { best = e; h.kind = Handle::CORNER; h.contour = chosen[k]; h.point = i; }
        }
    }
    return h;
}
// How much strip is left out at one corner.
static void shortenCorner(int i, size_t point) {
    const double automatic = bitShortening(drawing.contours[i], point, prm);
    const Pt at = base.contours[i].pts[point];
    const CornerFix* f = fixAt(base.contours[i], at);
    W v = f ? fmt(L"%.4g", f->shorter) : L"";
    const W text = L"How much shorter should the strip be at this corner, in mm?\n0 = not shorter. Empty = automatic: " +
                   (prm.bitDiameter <= 0 ? W(L"nothing, because no plexi router bit is entered in Settings.")
                    : automatic <= 0 ? W(L"nothing, because the router cuts this corner sharp.")
                                     : fmt(L"%.2f mm for a %.4g mm router bit.", automatic, prm.bitDiameter));
    while (prompt(wnd, L"Make corner shorter", text, v)) {
        double d;
        if (v.find_first_not_of(L" ") == W::npos) clearFix(base.contours[i], at);
        else if (toNumber(v, d) && d >= 0 && d <= 30) setFix(base.contours[i], at, d);
        else { info(L"Please enter a length from 0 to 30 mm, or leave the field empty.", MB_ICONWARNING); continue; }
        break;
    }
}
static void contourMenu(int mx, int my) {
    size_t edge = 0;
    double part = 0;
    int i = hitContour(mx, my, &edge, &part);
    if (i < 0 || !editable()) return;
    const Contour& c = drawing.contours[i];
    const bool sel = std::find(chosen.begin(), chosen.end(), i) != chosen.end();
    size_t corner = 0;
    double best = 1e9;
    for (size_t k = 0; k < c.pts.size(); k++) {
        POINT q = toView(c.pts[k]);
        double e = std::sqrt(std::pow(q.x - mx, 2.) + std::pow(q.y - my, 2.));
        if (e < best && isCorner(c, k)) { best = e; corner = k; }
    }
    HMENU m = CreatePopupMenu();
    if (c.closed && best < 1e9) {
        AppendMenuW(m, MF_STRING, ID_SHORTER, best <= 24 ? L"Make this corner shorter..." : L"Make the nearest corner shorter...");
        AppendMenuW(m, MF_SEPARATOR, 0, 0);
    }
    if (c.closed) {
        AppendMenuW(m, MF_STRING | (best < 1e9 ? 0 : MF_GRAYED), ID_STARTCORNER, L"Start at the nearest corner");
        AppendMenuW(m, MF_STRING, ID_STARTHERE, L"Start exactly here");
    }
    AppendMenuW(m, MF_STRING, ID_TURN, L"Turn the direction round");
    AppendMenuW(m, MF_SEPARATOR, 0, 0);
    if (chosen.size() > 1 || !sel) AppendMenuW(m, MF_STRING, ID_FIRST, L"Make this piece first");
    AppendMenuW(m, MF_STRING, ID_TOGGLE, sel ? L"Do not make this piece" : L"Make this piece");
    POINT p = {mx, my};
    ClientToScreen(view, &p);
    int cmd = TrackPopupMenu(m, TPM_RETURNCMD | TPM_LEFTALIGN | TPM_TOPALIGN, p.x, p.y, 0, wnd, 0);
    DestroyMenu(m);
    if (!cmd || !editable()) return;
    current = i;
    if (cmd == ID_TOGGLE && sel) {
        chosen.erase(std::find(chosen.begin(), chosen.end(), i));
        current = -1;
    } else if (cmd == ID_FIRST) {
        chosen.erase(std::remove(chosen.begin(), chosen.end(), i), chosen.end());
        chosen.insert(chosen.begin(), i);
    } else choose(i);
    if (cmd == ID_SHORTER) { shortenCorner(i, corner); rescale(); replan(); }
    else if (cmd == ID_STARTCORNER) startAt(i, corner);
    else if (cmd == ID_STARTHERE) startAt(i, splitEdge(base.contours[i], edge, part));
    else if (cmd == ID_TURN) turnRound(i);
    else replan();
}

// The handle under the mouse with its explanation, and a hint in the corner.
static void paintHandles(HDC d, const RECT& r) {
    RECT h = {16, 10, r.right - 16, 30};
    ui::text(d, L"Click a corner to start there.  Click a green number to turn the direction round.  Right-click a corner to make it shorter.", h, ui::small_, ui::MUTED,
             DT_LEFT | DT_VCENTER | DT_SINGLELINE | DT_END_ELLIPSIS);
    if (hover.kind == Handle::NONE || hover.contour < 0 || hover.contour >= (int)drawing.contours.size()) return;
    const Contour& c = drawing.contours[hover.contour];
    if (hover.point >= c.pts.size()) return;
    POINT p = toView(c.pts[hover.point]);
    const bool number = hover.kind == Handle::NUMBER;
    if (!number) { ui::circle(d, p.x, p.y, 11, ui::GREEN); ui::circle(d, p.x, p.y, 8, RGB(255, 255, 255)); ui::circle(d, p.x, p.y, 4.5, ui::GREEN); }
    const W t = number ? L"Turn the direction round" : L"Start here";
    int w = ui::width(d, t, ui::strong) + 24, x = p.x + 20, y = p.y - 42;
    if (x + w > r.right - 8) x = p.x - 20 - w;
    if (y < 34) y = p.y + 18;
    RECT q = {x, y, x + w, y + 28};
    ui::round(d, q, 6, ui::INK, ui::INK);
    ui::text(d, t, q, ui::strong, RGB(255, 255, 255), DT_CENTER | DT_VCENTER | DT_SINGLELINE);
}

static LRESULT CALLBACK viewProc(HWND h, UINT m, WPARAM w, LPARAM l) {
    switch (m) {
        case WM_ERASEBKGND: return 1;
        case WM_PAINT: {
            PAINTSTRUCT ps;
            HDC d = BeginPaint(h, &ps);
            RECT r;
            GetClientRect(h, &r);
            HDC k = CreateCompatibleDC(d);
            HBITMAP b = CreateCompatibleBitmap(d, r.right, r.bottom);
            HGDIOBJ o = SelectObject(k, b);
            paintView(k, r);
            BitBlt(d, 0, 0, r.right, r.bottom, k, 0, 0, SRCCOPY);
            SelectObject(k, o);
            DeleteObject(b);
            DeleteDC(k);
            EndPaint(h, &ps);
            return 0;
        }
        case WM_LBUTTONDOWN: {
            SetFocus(h);
            Handle q = jobRunning ? Handle() : handleAt(GET_X_LPARAM(l), GET_Y_LPARAM(l));
            if (q.kind != Handle::NONE) {
                if (!editable()) return 0;
                current = q.contour;
                hover.kind = Handle::NONE;
                if (q.kind == Handle::NUMBER) turnRound(q.contour); else startAt(q.contour, q.point);
                return 0;
            }
            int i = hitContour(GET_X_LPARAM(l), GET_Y_LPARAM(l));
            if (i < 0 || !editable()) return 0;
            std::vector<int>::iterator it = std::find(chosen.begin(), chosen.end(), i);
            if (it == chosen.end()) { chosen.push_back(i); current = i; }
            else { chosen.erase(it); current = -1; }
            replan();
            return 0;
        }
        case WM_RBUTTONUP: contourMenu(GET_X_LPARAM(l), GET_Y_LPARAM(l)); return 0;
        case WM_MOUSEMOVE: {
            Handle q = jobRunning ? Handle() : handleAt(GET_X_LPARAM(l), GET_Y_LPARAM(l));
            if (q.kind != hover.kind || q.contour != hover.contour || q.point != hover.point) { hover = q; InvalidateRect(h, 0, FALSE); }
            TRACKMOUSEEVENT t = {sizeof t, TME_LEAVE, h, 0};
            TrackMouseEvent(&t);
            break;
        }
        case WM_MOUSELEAVE: if (hover.kind != Handle::NONE) { hover = Handle(); InvalidateRect(h, 0, FALSE); } return 0;
        case WM_SETCURSOR:
            if (LOWORD(l) == HTCLIENT && hover.kind != Handle::NONE) { SetCursor(LoadCursor(0, IDC_HAND)); return TRUE; }
            break;
        case WM_DROPFILES: return SendMessageW(wnd, m, w, l);
    }
    return DefWindowProcW(h, m, w, l);
}

// ---------------------------------------------------------------- main window

static const int PANEL = 340, TOP = 58, BAR = 92, JOB_H = 188;

static double field(int id, double def) {
    wchar_t b[64];
    GetDlgItemTextW(wnd, id, b, 64);
    double d;
    return toNumber(b, d) ? d : def;
}
static void jogDown(int id) { post(Command(CMD_JOG, id == ID_JOGF ? 1 : -1)); }
static void jogUp() { ctl->jogRelease(); }
static void escape() { ctl->stop(); }

struct Placed { HWND h; int x, y, w, hgt; bool bottom, field; };
static std::vector<Placed> placed;     // x from the left edge of the panel, y from the header or the job card
static HWND place(HWND h, int x, int y, int w, int hgt, bool bottom = false, bool field = false) {
    Placed p = {h, x, y, w, hgt, bottom, field};
    placed.push_back(p);
    return h;
}
static void buildWindow() {
    using namespace ui;
    button(wnd, L"Open drawing", ID_OPEN, 200, 12, 118, 34, HEADER_PRIMARY, HEAD, strong);
    button(wnd, L"", ID_STRIP, 326, 12, 176, 34, HEADER_PICK, HEAD);
    button(wnd, L"Settings", ID_STRIPSET, 510, 12, 86, 34, HEADER, HEAD);
    button(wnd, L"Tests", ID_TESTS, 604, 12, 72, 34, HEADER, HEAD);
    button(wnd, L"More", ID_MORE, 684, 12, 72, 34, HEADER, HEAD);
    showProfiles();
    const int f[] = {ID_SCALE, ID_COPIES, ID_OFFSET, ID_GAP};
    const W v[] = {L"1", L"1", fmt(L"%.6g", prm.offset), fmt(L"%.6g", prm.gap)};
    for (int i = 0; i < 4; i++) place(edit(wnd, v[i], f[i], 0, 0, 67, 30), 24 + 75 * i, 62, 67, 30, false, true);
    struct B { int id; const wchar_t* t; int x, y, w, h; Style s; HFONT f; };
    const B b[] = {
        {ID_ALL, L"Select all", 24, 102, 76, 32, NORMAL, 0}, {ID_NONE, L"Clear", 104, 102, 52, 32, NORMAL, 0},
        {ID_REVERSE, L"Reverse", 160, 102, 66, 32, NORMAL, 0}, {ID_NEXTSTART, L"Next corner", 230, 102, 86, 32, NORMAL, 0},
        {ID_HOME, L"Home machine", 24, 188, 292, 38, PRIMARY, strong},
        {ID_JOGB, L"\x00AB  Back (hold)", 24, 234, 142, 36, NORMAL, 0}, {ID_JOGF, L"Feed (hold)  \x00BB", 174, 234, 142, 36, NORMAL, 0},
        {ID_FEEDBY, L"Feed", 110, 278, 56, 32, NORMAL, 0}, {ID_RETRACT, L"Retract strip", 174, 278, 142, 32, NORMAL, 0},
        {ID_CLAMP, L"Clamp", 24, 318, 92, 32, NORMAL, 0}, {ID_SPINDLE, L"Cutter motor", 120, 318, 100, 32, NORMAL, 0}, {ID_TESTSLOT, L"Test slot", 224, 318, 92, 32, NORMAL, 0},
        {ID_BEND, L"Move bender", 110, 358, 206, 32, NORMAL, 0}};
    for (size_t i = 0; i < sizeof b / sizeof b[0]; i++) {
        if (b[i].id == ID_FEEDBY) place(edit(wnd, L"100", ID_DIST, 0, 0, 56, 32), 24, 278, 56, 32, false, true);
        if (b[i].id == ID_BEND) place(edit(wnd, L"0", ID_ANGLE, 0, 0, 56, 32), 24, 358, 56, 32, false, true);
        place(button(wnd, b[i].t, b[i].id, 0, 0, b[i].w, b[i].h, b[i].s, CARD, b[i].f), b[i].x, b[i].y, b[i].w, b[i].h);
    }
    setHold(GetDlgItem(wnd, ID_JOGF), jogDown, jogUp);
    setHold(GetDlgItem(wnd, ID_JOGB), jogDown, jogUp);
    place(button(wnd, L"START", ID_START, 0, 0, 200, 48, NORMAL, CARD, title), 24, 74, 200, 48, true);
    place(button(wnd, L"Pause", ID_PAUSE, 0, 0, 84, 48, NORMAL, CARD, strong), 232, 74, 84, 48, true);
    place(button(wnd, L"STOP   (Esc)", ID_STOP, 0, 0, 292, 46, DANGER, CARD, title), 24, 130, 292, 46, true);
}
static int panelLeft(const RECT& r) { return std::max<int>(300, r.right - PANEL); }
static int jobTop(const RECT& r) { return std::max<int>(TOP + 412, r.bottom - JOB_H - 12); }

static void layout() {
    RECT r;
    GetClientRect(wnd, &r);
    int left = panelLeft(r);
    MoveWindow(view, 0, TOP, left, std::max<int>(50, r.bottom - BAR - TOP), TRUE);
    for (size_t i = 0; i < placed.size(); i++) {
        const Placed& p = placed[i];
        int y = p.y + (p.bottom ? jobTop(r) : TOP);
        if (p.field) ui::moveEdit(p.h, left + p.x, y, p.w, p.hgt); else MoveWindow(p.h, left + p.x, y, p.w, p.hgt, TRUE);
    }
    InvalidateRect(wnd, 0, TRUE);
}

static bool jobReady() { return !job.ops.empty() && job.error.empty(); }

static void lamp(HDC d, int x, int y, const wchar_t* t, bool on, COLORREF c) {
    ui::circle(d, x + 5, y + 9, 4.5, on ? c : RGB(200, 208, 205));
    RECT q = {x + 14, y, x + 90, y + 18};
    ui::text(d, t, q, ui::small_, on ? ui::INK : ui::MUTED);
}
static void paintMain(HDC d, const RECT& r) {
    using namespace ui;
    const int left = panelLeft(r), jt = jobTop(r);
    HBRUSH page = CreateSolidBrush(PAGE), head = CreateSolidBrush(HEAD), white = CreateSolidBrush(CARD), rule = CreateSolidBrush(LINE);
    RECT h = {0, 0, r.right, TOP}, p = {left, TOP, r.right, r.bottom}, b = {0, r.bottom - BAR, left, r.bottom};
    FillRect(d, &h, head); FillRect(d, &p, page); FillRect(d, &b, white);
    // Name and connection.
    DrawIconEx(d, 16, 13, (HICON)LoadImageW(inst, MAKEINTRESOURCEW(1), IMAGE_ICON, 32, 32, LR_SHARED), 32, 32, 0, 0, DI_NORMAL);
    RECT n1 = {58, 11, 196, 31}, n2 = {58, 30, 196, 47};
    ui::text(d, L"Dobosen Control", n1, strong, RGB(255, 255, 255));
    ui::text(d, L"DBX-A130", n2, small_, RGB(150, 168, 172));
    const W st = simulated ? L"Simulation" : L"Machine connected";
    int w = ui::width(d, st, strong) + 42;
    RECT pill = {r.right - 16 - w, 14, r.right - 16, 44}, pt = {pill.left + 28, 14, pill.right, 44};
    if (pill.left > 764) {
        ui::round(d, pill, 15, HEAD2, simulated ? RGB(240, 160, 50) : RGB(60, 190, 120));
        circle(d, pill.left + 16, 29, 4.5, simulated ? RGB(240, 160, 50) : RGB(60, 190, 120));
        ui::text(d, st, pt, strong, RGB(255, 255, 255));
    }
    // Cards.
    RECT c1 = {left + 12, TOP + 12, left + 328, TOP + 146}, c2 = {left + 12, TOP + 154, left + 328, TOP + 402}, c3 = {left + 12, jt, left + 328, jt + JOB_H};
    ui::round(d, c1, 8, CARD, LINE); ui::round(d, c2, 8, CARD, LINE); ui::round(d, c3, 8, CARD, LINE);
    RECT t1 = {c1.left + 12, c1.top + 7, c1.right, c1.top + 29}, t2 = {c2.left + 12, c2.top + 8, c2.right - 12, c2.top + 30};
    ui::text(d, L"Drawing", t1, strong, INK);
    ui::text(d, L"Machine", t2, strong, INK);
    ui::text(d, shown.homed ? L"homed" : L"not homed", t2, small_, shown.homed ? GREEN : AMBER, DT_RIGHT | DT_VCENTER | DT_SINGLELINE);
    if (!fileName.empty()) { RECT q = {t1.left + 70, t1.top, c1.right - 12, t1.bottom}; ui::text(d, fileName, q, small_, MUTED, DT_RIGHT | DT_VCENTER | DT_SINGLELINE | DT_END_ELLIPSIS); }
    const wchar_t* cap[] = {L"Scale", L"Copies", L"Offset mm", L"Gap mm"};
    for (int i = 0; i < 4; i++) { RECT q = {left + 24 + 75 * i, TOP + 43, left + 98 + 75 * i, TOP + 60}; ui::text(d, cap[i], q, small_, MUTED); }
    RECT mm = {left + 85, TOP + 278, left + 110, TOP + 310}, dg = {left + 85, TOP + 358, left + 110, TOP + 390};
    ui::text(d, L"mm", mm, small_, MUTED);
    ui::text(d, L"deg", dg, small_, MUTED);
    paintFields(wnd, d);
    // Job.
    RECT js = {c3.left + 12, jt + 9, c3.right - 12, jt + 31}, jw = {js.left, jt + 32, js.right, jt + 68};
    if (!job.error.empty()) ui::text(d, wide(job.error), js, strong, RED, DT_LEFT | DT_VCENTER | DT_SINGLELINE | DT_END_ELLIPSIS);
    else if (!job.pieceStart.empty()) {
        double m = (job.stripLength + prm[BEND_DIST] + prm.gap) / 1000;
        ui::text(d, fmt(job.pieceStart.size() == 1 ? L"%.0f piece" : L"%.0f pieces", job.pieceStart.size()), js, strong, INK);
        ui::text(d, fmt(L"%.0f slots  \x00B7  %.2f m of strip", job.slots.size(), m), js, small_, MUTED, DT_RIGHT | DT_VCENTER | DT_SINGLELINE);
    } else ui::text(d, drawing.contours.empty() ? L"No drawing open" : L"Nothing selected", js, strong, MUTED);
    W all;
    for (size_t i = 0; i < job.warnings.size(); i++) if (all.find(wide(job.warnings[i])) == W::npos) all += (all.empty() ? L"" : L"  ") + wide(job.warnings[i]);
    if (!all.empty()) ui::text(d, all, jw, small_, AMBER, DT_WORDBREAK | DT_END_ELLIPSIS | DT_EDITCONTROL);
    // Status bar.
    RECT e = {0, b.top, left, b.top + 1};
    FillRect(d, &e, rule);
    const bool work = shown.state == ST_RUNNING || shown.state == ST_PAUSED;
    const COLORREF sc = shown.state == ST_FAULT ? RED : shown.state == ST_PAUSED ? AMBER : shown.state == ST_IDLE ? (shown.homed ? GREEN : AMBER) : BLUE;
    if (work && shown.opCount > 0) {
        RECT g = {0, b.top, (LONG)((double)left * shown.op / shown.opCount), b.top + 5}, k = {0, b.top, left, b.top + 5};
        FillRect(d, &k, page);
        HBRUSH q = CreateSolidBrush(shown.state == ST_PAUSED ? AMBER : GREEN);
        FillRect(d, &g, q);
        DeleteObject(q);
    }
    circle(d, 24, b.top + 27, 6, sc);
    RECT msg = {40, b.top + 12, left - (work ? 170 : 16), b.top + 42};
    const bool lng = ui::width(d, wide(shown.message), title) > msg.right - msg.left;   // long fault texts get two small lines
    ui::text(d, wide(shown.message), msg, lng ? strong : title, shown.state == ST_FAULT ? RED : INK,
             lng ? DT_WORDBREAK | DT_END_ELLIPSIS | DT_EDITCONTROL : DT_VCENTER | DT_SINGLELINE | DT_END_ELLIPSIS);
    if (work) {
        size_t k = 0;
        while (k + 1 < job.pieceStart.size() && shown.feed >= job.pieceStart[k + 1]) k++;
        RECT q = {left - 166, b.top + 12, left - 16, b.top + 42};
        ui::text(d, fmt(L"Piece %.0f of %.0f   %.0f %%", k + 1., job.pieceStart.size(), shown.opCount ? 100. * shown.op / shown.opCount : 0), q, strong, MUTED, DT_RIGHT | DT_VCENTER | DT_SINGLELINE);
    }
    const wchar_t* rn[] = {L"Strip", L"Encoder", L"Bender", L"Cutter", L"Swing"};
    const W rv[] = {fmt(L"%.1f mm", shown.pos[AX_FEED]), fmt(L"%.1f mm", shown.encoder), fmt(L"%.1f\x00B0", shown.pos[AX_BEND]), fmt(L"%.1f mm", shown.pos[AX_LIFT]), fmt(L"%.1f\x00B0", shown.pos[AX_SWING])};
    const int rx[] = {16, 104, 192, 262, 338};
    for (int i = 0; i < 5; i++) {
        RECT a = {rx[i], b.top + 48, rx[i] + 86, b.top + 63}, v = {rx[i], b.top + 63, rx[i] + 90, b.top + 83};
        ui::text(d, rn[i], a, small_, MUTED);
        ui::text(d, rv[i], v, strong, INK);
    }
    const struct { const wchar_t* t; bool on; COLORREF c; } l[] = {
        {L"Homed", shown.homed, GREEN}, {L"Clamped", ((shown.inputs >> IN_CLAMPED) & 1) != 0, GREEN}, {L"Motor", ((shown.outputs >> OUT_SPINDLE) & 1) != 0, AMBER},
        {L"Button", ((shown.inputs >> IN_BTN_FEED) & 3) != 0, GREEN}, {L"Bender 0", ((shown.inputs >> IN_BEND_HOME) & 1) != 0, GREEN},
        {L"Cutter 0", ((shown.inputs >> IN_LIFT_HOME) & 1) != 0, GREEN}, {L"Swing 0", ((shown.inputs >> IN_SWING_HOME) & 1) != 0, GREEN},
        {L"Valve", ((shown.outputs >> OUT_CLAMP) & 1) != 0, AMBER}};
    for (int i = 0; i < 8; i++) lamp(d, std::max(404, left - 276) + 68 * (i % 4), b.top + 47 + 19 * (i / 4), l[i].t, l[i].on, l[i].c);
    DeleteObject(page); DeleteObject(head); DeleteObject(white); DeleteObject(rule);
}

static void loadDrawing(const W& path) {
    if (!editable()) return;
    std::string data;
    if (!readFile(path, data)) { info(L"The file could not be opened.", MB_ICONERROR); return; }
    W ext = path.size() > 4 ? path.substr(path.size() - 4) : L"";
    Drawing d;
    std::string e = !_wcsicmp(ext.c_str(), L".plt") ? loadPlt(data, d) : loadDxf(data, d);
    if (!e.empty()) { info(wide(e), MB_ICONERROR); return; }
    if (prm.holesClockwise > .5)
        for (size_t i = 0; i < d.contours.size(); i++) if (d.contours[i].hole) reverseContour(d.contours[i]);
    base = d;
    rescale();
    chosen.clear();
    current = -1;
    for (size_t i = 0; i < drawing.contours.size() && drawing.contours.size() == 1; i++) chosen.push_back((int)i);
    fileName = path.substr(path.find_last_of(L'\\') + 1);
    SetWindowTextW(wnd, (fileName + L" - " + TITLE).c_str());
    replan();
    if (!d.notes.empty()) {
        W s;
        for (size_t i = 0; i < d.notes.size(); i++) s += wide(d.notes[i]) + L"\n";
        info(s, MB_ICONWARNING);
    }
}
static bool pickFile(W& path, const wchar_t* filter, bool save, const wchar_t* ext) {
    wchar_t b[MAX_PATH] = L"";
    OPENFILENAMEW o = {};
    o.lStructSize = sizeof o; o.hwndOwner = wnd; o.lpstrFilter = filter; o.lpstrFile = b; o.nMaxFile = MAX_PATH; o.lpstrDefExt = ext;
    o.Flags = OFN_HIDEREADONLY | OFN_NOCHANGEDIR | (save ? OFN_OVERWRITEPROMPT : OFN_FILEMUSTEXIST);
    if (!(save ? GetSaveFileNameW(&o) : GetOpenFileNameW(&o))) return false;
    path = b;
    return true;
}

static void startJob() {
    if (!job.error.empty()) { info(wide(job.error), MB_ICONWARNING); return; }
    if (job.ops.empty()) { info(L"Select at least one contour: click on it in the drawing."); return; }
    if (!shown.homed) { info(L"Home the machine first.", MB_ICONWARNING); return; }
    W s = fromUtf8(prm.profiles[prm.current].name) + fmt(L": start %.0f piece(s), %.2f m?\n\n", job.pieceStart.size(), (job.stripLength + prm[BEND_DIST] + prm.gap) / 1000);
    if (!simulated) s += L"- The strip is in the rollers and reaches past the cutter.\n- The cover is closed and nobody reaches into the machine.\n- Compressed air is on.";
    if (!ask(s, L"Start")) return;
    Command c(CMD_RUN);
    c.ops = job.ops;
    if (post(c)) jobRunning = true;
}

static void calibrate() {
    if (lastFeed <= 0) { info(L"First feed a length with the \"Feed\" button (for example 500 mm), then measure how far the strip really moved."); return; }
    if (shown.state != ST_IDLE) { MessageBeep(MB_ICONWARNING); return; }
    double m = lastFeed;
    if (!promptNumber(wnd, L"Calibrate feed", fmt(L"The last feed was %.2f mm. How far did the strip really move, in mm?", lastFeed), m)) return;
    if (m < lastFeed * 0.8 || m > lastFeed * 1.2 || lastFeed < 50) { info(L"This value is not plausible. Feed at least 50 mm and measure again.", MB_ICONWARNING); return; }
    Params p = prm;
    p.v[X_PPU] = prm[X_PPU] * lastFeed / m;
    double enc = shown.encoder - encBefore;
    W s = fmt(L"Feed: %.4f -> %.4f pulses per mm\n", prm[X_PPU], p[X_PPU]);
    if (prm[HAS_ENC] > .5 && std::fabs(enc) > lastFeed * 0.5) {
        p.v[ENC_PPU] = enc * prm[ENC_PPU] / m;
        s += fmt(L"Encoder: %.4f -> %.4f pulses per mm\n", prm[ENC_PPU], p[ENC_PPU]);
    }
    if (ask(s + L"\nUse these values?", L"Use them") && applySettings(p, wnd)) lastFeed = 0;
}

static double arcRadius;      // of the last test arc; negative = right bend
static void testArc(bool left) {
    if (!editable()) return;
    double r = prm[TEST_R];
    if (!promptNumber(wnd, left ? L"Test arc, left bend" : L"Test arc, right bend",
                      L"Radius of the test arc in mm. The piece is about 200 mm long.\nAfter making it, measure the radius and use Tests > Enter test arc result.", r)) return;
    if (r < 8 || r > 500) { info(L"Choose a radius between 8 and 500 mm.", MB_ICONWARNING); return; }
    Contour c;
    double sweep = std::min(200 / r, 5.), side = left ? 1 : -1;
    for (int i = 0; i <= 400; i++) c.pts.push_back(Pt(r * std::sin(sweep * i / 400), side * r * (1 - std::cos(sweep * i / 400))));
    base = Drawing();
    base.contours.push_back(c);
    SetDlgItemTextW(wnd, ID_SCALE, L"1");
    scaleNow = 1;
    rescale();
    chosen.assign(1, 0);
    current = -1;
    arcRadius = r * side;
    SetWindowTextW(wnd, (fmt(L"Test arc R%.4g - ", r) + TITLE).c_str());
    replan();
}
static void arcResult() {
    if (!editable()) return;
    if (arcRadius == 0) { info(L"Make a test arc first: Tests > Test arc."); return; }
    double want = std::fabs(arcRadius), got = want;
    if (!promptNumber(wnd, L"Test arc result", fmt(L"The arc was meant to have a radius of %.4g mm.\nWhich radius did you measure, in mm? (Lay it on a drawn circle.)", want), got)) return;
    Params p = prm;
    bool left = arcRadius > 0;
    std::string e = applyArcResult(p, want, got, left);
    if (!e.empty()) { info(wide(e), MB_ICONWARNING); return; }
    ParamId k = left ? K_POSCONT : K_NEGCONT;
    if (ask(W(left ? L"Left" : L"Right") + fmt(L" bends: strength %.1f %% -> %.1f %%\n\nUse this for \"", prm[k] * 100, p[k] * 100) +
            fromUtf8(prm.profiles[prm.current].name) + L"\"? Then make another test arc to check.", L"Use it"))
        applySettings(p, wnd);
}

static const wchar_t* HELP =
    L"1.  Home machine - after switching on, after a stop and after a fault.\n"
    L"2.  Open drawing (DXF or PLT, 1 unit = 1 mm; otherwise set Scale).\n"
    L"3.  Click the contours to make; the numbers show the order.\n"
    L"     Click a corner to start there, click the green number to turn the direction round.\n     Right-click a line for more."
    L" Reverse and Next corner act on the piece you clicked last.\n"
    L"4.  Put the strip in and feed it until it reaches past the cutter.\n"
    L"5.  START.  Pause waits after the current step.  Esc or STOP stops at once.\n\n"
    L"After a job the strip ends at the bender. \"Retract strip\" pulls it back to the cutter.\n\n"
    L"The STOP button on screen depends on the computer. In danger use the red emergency stop on the machine.";

static void command(int id) {
    switch (id) {
        case ID_OPEN: { W p; if (editable() && pickFile(p, L"Drawings (*.dxf;*.plt)\0*.dxf;*.plt\0All files\0*.*\0", false, 0)) loadDrawing(p); break; }
        case ID_SAVETEXT: { W p; if (job.ops.empty()) info(L"There is no job yet."); else if (pickFile(p, L"Text (*.txt)\0*.txt\0", true, L"txt") && !writeFile(p, jobText(job))) info(L"The file could not be written.", MB_ICONERROR); break; }
        case ID_EXIT: SendMessageW(wnd, WM_CLOSE, 0, 0); break;
        case ID_SETTINGS: if (editable()) settingsDialog(); break;
        case ID_IMPORT: {
            if (!editable()) break;
            W p;
            info(L"Choose the file ParaGroup.ini in the folder of the original program.");
            if (!pickFile(p, L"ParaGroup.ini\0ParaGroup.ini\0", false, 0)) break;
            Params q = prm; W what;
            std::string e = importOriginal(p.substr(0, p.find_last_of(L'\\') + 1), q, what);
            if (!e.empty()) info(wide(e), MB_ICONERROR);
            else if (applySettings(q, wnd)) info(L"Imported " + what + L".\nThe original files were not changed.");
            break;
        }
        case ID_NOTEPAD: if (saveSettings()) ShellExecuteW(wnd, L"open", L"notepad.exe", (L"\"" + configPath() + L"\"").c_str(), 0, SW_SHOW); break;
        case ID_RELOAD: {
            std::string t; Params q = prm;
            if (!editable()) break;
            if (!readFile(configPath(), t)) { info(L"There is no settings file yet.", MB_ICONWARNING); break; }
            std::string e = loadConfig(t, q);
            if (!e.empty()) info(wide(e), MB_ICONERROR); else if (applySettings(q, wnd)) info(L"Settings loaded.");
            break;
        }
        case ID_CALIBRATE: calibrate(); break;
        case ID_BUTTONS:
            buttonsOn = !buttonsOn;
            ctl->enableButtons(buttonsOn);
            CheckMenuItem(moreMenu, ID_BUTTONS, buttonsOn ? MF_CHECKED : MF_UNCHECKED);
            break;
        case ID_TESTARC: testArc(true); break;
        case ID_TESTARCR: testArc(false); break;
        case ID_ARCRESULT: arcResult(); break;
        case ID_SWING0: post(Command(CMD_AXIS_TO, AX_SWING, 0)); break;
        case ID_SWING180:
            if (ask(L"This turns the cutter head to the back of the strip (180 degrees), as needed for inside corners.\n\nRemove the strip, watch the cutter, and be ready to press the emergency stop.", L"Turn it"))
                post(Command(CMD_AXIS_TO, AX_SWING, 180));
            break;
        case ID_HELPTEXT: info(HELP); break;
        case ID_ABOUT: info(L"Dobosen Control 2.2\nfor the DBX-A130 / A130X with ADTECH ADT-8940A1 card\n\n" + cardInfo + L"\n\n" + cardDetails); break;
        case ID_ALL: if (editable()) { current = -1; chosen.clear(); for (size_t i = 0; i < drawing.contours.size(); i++) chosen.push_back((int)i); replan(); } break;
        case ID_NONE: if (editable()) { current = -1; chosen.clear(); replan(); } break;
        case ID_REVERSE: if (editable()) { for (size_t i = 0; i < chosen.size(); i++) if (current < 0 || chosen[i] == current) reverseContour(base.contours[chosen[i]]); rescale(); replan(); } break;
        case ID_NEXTSTART:
            if (!editable()) break;
            for (size_t i = 0; i < chosen.size(); i++) {
                if (current >= 0 && chosen[i] != current) continue;
                Contour& c = base.contours[chosen[i]];
                for (size_t k = 1; c.closed && k < c.pts.size(); k++) if (isCorner(c, k)) { setStart(c, k); break; }
            }
            rescale(); replan();
            break;
        case ID_STRIP: {
            int m = ui::selected(GetDlgItem(wnd, ID_STRIP));
            if (m == prm.current) break;
            Params q = prm;
            q.selectProfile(m);
            if (!editable() || !applySettings(q, wnd)) ui::select(GetDlgItem(wnd, ID_STRIP), prm.current);
            break;
        }
        case ID_STRIPSET: if (editable()) stripDialog(); break;
        case ID_TESTS: case ID_MORE: {
            RECT b;
            GetWindowRect(GetDlgItem(wnd, id), &b);
            TrackPopupMenu(id == ID_TESTS ? testMenu : moreMenu, TPM_LEFTALIGN | TPM_TOPALIGN, b.left, b.bottom + 2, 0, wnd, 0);
            break;
        }
        case ID_START: startJob(); break;
        case ID_PAUSE: if (shown.state == ST_PAUSED || pausing) { ctl->pause(false); pausing = false; }
            else if (jobRunning) { ctl->pause(true); pausing = true; }
            break;
        case ID_STOP: ctl->stop(); break;
        case ID_HOME:
            if (simulated || ask(L"Home the machine?\n\nThe cutter goes up, the clamp opens, then the cutter swing and the bender move. Keep hands clear.", L"Home"))
                post(Command(CMD_HOME));
            break;
        case ID_FEEDBY: {
            double d = field(ID_DIST, 0);
            if (d == 0 || std::fabs(d) > 5000) { info(L"Enter a length up to 5000 mm.", MB_ICONWARNING); break; }
            encBefore = shown.encoder;
            if (post(Command(CMD_FEED_BY, 0, d))) lastFeed = d;
            break;
        }
        case ID_RETRACT: post(Command(CMD_FEED_BY, 0, -std::fabs(prm[FEED_ZERO]))); break;
        case ID_CLAMP: post(Command(CMD_OUTPUT, OUT_CLAMP, !((shown.outputs >> OUT_CLAMP) & 1))); break;
        case ID_SPINDLE: {
            bool on = (shown.outputs >> OUT_SPINDLE) & 1;
            if (on || simulated || ask(L"Switch the cutter motor on?", L"Switch on")) post(Command(CMD_OUTPUT, OUT_SPINDLE, !on));
            break;
        }
        case ID_BEND: post(Command(CMD_AXIS_TO, AX_BEND, field(ID_ANGLE, 0))); break;
        case ID_TESTSLOT: {
            static double corner = 90;
            if (!promptNumber(wnd, L"Test slot", L"Cuts one slot at the present strip position.\nFor a corner of how many degrees? (90 = right angle)", corner)) break;
            if (corner < 5 || corner > 170) { corner = 90; info(L"Choose an angle from 5 to 170 degrees.", MB_ICONWARNING); break; }
            Command c(CMD_OPS);
            c.ops = slotOps(corner, prm, false);
            post(c);
            break;
        }
    }
}

static void fieldsChanged(int id) {
    if (jobRunning) return;
    if (id == ID_SCALE) {
        double s = field(ID_SCALE, 0);
        if (!(s > 0 && s <= 1000) || s == scaleNow) return;
        scaleNow = s;
        rescale();
    } else if (id == ID_COPIES) copies = (int)std::max(1., std::min(200., field(ID_COPIES, 1)));
    else if (id == ID_OFFSET) { double o = field(ID_OFFSET, prm.offset); if (std::fabs(o) <= 20) prm.offset = o; }
    else if (id == ID_GAP) { double g = field(ID_GAP, prm.gap); if (g >= 0 && g <= 500) prm.gap = g; }
    replan();
}

static void tick() {
    // Works while a dialog or message box is open, too.
    DWORD pid = 0;
    GetWindowThreadProcessId(GetForegroundWindow(), &pid);
    if (pid == GetCurrentProcessId() && (GetAsyncKeyState(VK_ESCAPE) & 0x8000)) ctl->stop();
    Status s = ctl->status();
    bool work = s.state == ST_RUNNING || s.state == ST_PAUSED;
    static bool wasWork = false;
    if (jobRunning && wasWork && !work) {
        jobRunning = false;
        MessageBeep(s.state == ST_FAULT ? MB_ICONERROR : MB_ICONASTERISK);
        InvalidateRect(view, 0, FALSE);
    }
    // The job was refused before its first step.
    if (jobRunning && !wasWork && s.state == ST_FAULT) jobRunning = false;
    wasWork = work;
    if (s.feed != shown.feed || work) if (jobRunning) InvalidateRect(view, 0, FALSE);
    bool same = s.message == shown.message && s.state == shown.state && s.inputs == shown.inputs && s.outputs == shown.outputs &&
                s.homed == shown.homed && s.op == shown.op && s.encoder == shown.encoder;
    for (int i = 1; i < 5; i++) same = same && s.pos[i] == shown.pos[i];
    // While a job runs, everything but Pause and STOP is locked. The feed buttons must stay
    // enabled during short commands: they are being held then.
    static bool locked = false;
    if (work != locked) {
        locked = work;
        const int ids[] = {ID_OPEN, ID_STRIP, ID_STRIPSET, ID_TESTS, ID_MORE, ID_SCALE, ID_COPIES, ID_OFFSET, ID_GAP, ID_ALL, ID_NONE, ID_REVERSE, ID_NEXTSTART, ID_HOME,
                           ID_JOGB, ID_JOGF, ID_DIST, ID_FEEDBY, ID_RETRACT, ID_CLAMP, ID_SPINDLE, ID_TESTSLOT, ID_ANGLE, ID_BEND, ID_START};
        for (size_t i = 0; i < sizeof ids / sizeof ids[0]; i++) EnableWindow(GetDlgItem(wnd, ids[i]), !work);
        InvalidateRect(wnd, 0, FALSE);
    }
    // The next sensible step is green: home first, then start.
    ui::restyle(GetDlgItem(wnd, ID_HOME), s.homed ? ui::NORMAL : ui::PRIMARY, L"Home machine");
    ui::restyle(GetDlgItem(wnd, ID_START), s.homed && jobReady() ? ui::PRIMARY : ui::NORMAL, L"START");
    if (!work || s.state == ST_PAUSED) pausing = false;
    ui::restyle(GetDlgItem(wnd, ID_PAUSE), s.state == ST_PAUSED || pausing ? ui::ACTIVE : ui::NORMAL, s.state == ST_PAUSED ? L"Continue" : pausing ? L"Pausing..." : L"Pause");
    EnableWindow(GetDlgItem(wnd, ID_PAUSE), work);
    const bool cl = (s.outputs >> OUT_CLAMP) & 1, sp = (s.outputs >> OUT_SPINDLE) & 1;
    ui::restyle(GetDlgItem(wnd, ID_CLAMP), cl ? ui::ACTIVE : ui::NORMAL, cl ? L"Release" : L"Clamp");
    ui::restyle(GetDlgItem(wnd, ID_SPINDLE), sp ? ui::ACTIVE : ui::NORMAL, sp ? L"Motor off" : L"Cutter motor");
    if (same) return;
    const bool homeChanged = s.homed != shown.homed;
    shown = s;
    RECT r;
    GetClientRect(wnd, &r);
    RECT b = {0, r.bottom - BAR, panelLeft(r), r.bottom};
    InvalidateRect(wnd, &b, FALSE);
    if (homeChanged) InvalidateRect(wnd, 0, FALSE);
}

static LRESULT CALLBACK wndProc(HWND h, UINT m, WPARAM w, LPARAM l) {
    LRESULT z;
    if (ui::handle(h, m, w, l, &z)) return z;
    switch (m) {
        case WM_SIZE: if (view) layout(); return 0;
        case WM_GETMINMAXINFO: ((MINMAXINFO*)l)->ptMinTrackSize.x = 1000; ((MINMAXINFO*)l)->ptMinTrackSize.y = 700; return 0;
        case WM_ERASEBKGND: return 1;
        case WM_PAINT: {
            PAINTSTRUCT ps;
            HDC d = BeginPaint(h, &ps);
            RECT r;
            GetClientRect(h, &r);
            HDC k = CreateCompatibleDC(d);
            HBITMAP b = CreateCompatibleBitmap(d, r.right, r.bottom);
            HGDIOBJ o = SelectObject(k, b);
            paintMain(k, r);
            BitBlt(d, ps.rcPaint.left, ps.rcPaint.top, ps.rcPaint.right - ps.rcPaint.left, ps.rcPaint.bottom - ps.rcPaint.top, k, ps.rcPaint.left, ps.rcPaint.top, SRCCOPY);
            SelectObject(k, o);
            DeleteObject(b);
            DeleteDC(k);
            EndPaint(h, &ps);
            return 0;
        }
        case WM_COMMAND:
            if (HIWORD(w) == EN_CHANGE && l) fieldsChanged(LOWORD(w));
            else if (HIWORD(w) == EN_KILLFOCUS && (LOWORD(w) == ID_OFFSET || LOWORD(w) == ID_GAP)) saveSettings();
            else if (HIWORD(w) <= 1 && LOWORD(w) != ID_JOGB && LOWORD(w) != ID_JOGF) command(LOWORD(w));
            return 0;
        case WM_TIMER: tick(); return 0;
        case WM_DROPFILES: {
            wchar_t p[MAX_PATH];
            if (DragQueryFileW((HDROP)w, 0, p, MAX_PATH)) loadDrawing(p);
            DragFinish((HDROP)w);
            return 0;
        }
        case WM_CLOSE:
            if (jobRunning && !ask(L"A job is running. Stop it and close the program?", L"Stop and close")) return 0;
            DestroyWindow(h);
            return 0;
        case WM_DESTROY: PostQuitMessage(0); return 0;
    }
    return DefWindowProcW(h, m, w, l);
}

static void buildMenus() {
    HMENU t = testMenu = CreatePopupMenu(), m = moreMenu = CreatePopupMenu();
    AppendMenuW(t, MF_STRING, ID_TESTARC, L"Test arc, &left bend...");
    AppendMenuW(t, MF_STRING, ID_TESTARCR, L"Test arc, &right bend...");
    AppendMenuW(t, MF_STRING, ID_ARCRESULT, L"&Enter test arc result...");
    AppendMenuW(t, MF_SEPARATOR, 0, 0);
    AppendMenuW(t, MF_STRING, ID_CALIBRATE, L"&Calibrate feed length...");
    AppendMenuW(t, MF_SEPARATOR, 0, 0);
    AppendMenuW(t, MF_STRING, ID_SWING180, L"Turn cutter to the &back (180 deg)");
    AppendMenuW(t, MF_STRING, ID_SWING0, L"Turn cutter to the &front (0 deg)");
    AppendMenuW(m, MF_STRING, ID_HELPTEXT, L"&How to use\tF1");
    AppendMenuW(m, MF_STRING, ID_SAVETEXT, L"&Save job as text...");
    AppendMenuW(m, MF_STRING | MF_CHECKED, ID_BUTTONS, L"Use the feed &buttons on the machine");
    AppendMenuW(m, MF_SEPARATOR, 0, 0);
    AppendMenuW(m, MF_STRING, ID_SETTINGS, L"All &machine settings (experts)...");
    AppendMenuW(m, MF_STRING, ID_NOTEPAD, L"Edit settings and bend table in &Notepad");
    AppendMenuW(m, MF_STRING, ID_RELOAD, L"&Reload settings file");
    AppendMenuW(m, MF_STRING, ID_IMPORT, L"&Import from the original program...");
    AppendMenuW(m, MF_SEPARATOR, 0, 0);
    AppendMenuW(m, MF_STRING, ID_ABOUT, L"&About");
    AppendMenuW(m, MF_STRING, ID_EXIT, L"E&xit");
}

int WINAPI WinMain(HINSTANCE hi, HINSTANCE, LPSTR, int show) {
    inst = hi;
    HANDLE once = CreateMutexW(0, TRUE, L"DobosenControl.Single");
    if (once && GetLastError() == ERROR_ALREADY_EXISTS) { MessageBoxW(0, L"The program is already running.", TITLE, MB_OK | MB_ICONWARNING); return 0; }
    INITCOMMONCONTROLSEX ic = {sizeof ic, ICC_LISTVIEW_CLASSES | ICC_STANDARD_CLASSES};
    InitCommonControlsEx(&ic);
    timeBeginPeriod(1);
    dir = exeDir();

    W startNote;
    std::string t, e;
    bool have = readFile(configPath(), t);
    if (have && t.find("[other_material]") == std::string::npos && t.find("[profile]") == std::string::npos) {   // written by version 1.0, folded edge only
        MoveFileExW(configPath().c_str(), (configPath() + L".old").c_str(), MOVEFILE_REPLACE_EXISTING);
        have = false;
    }
    if (have && !(e = loadConfig(t, prm)).empty()) startNote = L"DobosenControl.ini has an error and was not used:\n" + wide(e);
    else if (!have && GetFileAttributesW((dir + L"SysPara").c_str()) != INVALID_FILE_ATTRIBUTES) {
        W what;
        e = importOriginal(dir, prm, what);
        if (e.empty()) {
            startNote = L"The settings of the original program were imported (" + what + L").\nThe original files were not changed.";
            writeFile(configPath(), saveConfig(prm));
        } else startNote = L"The settings of the original program could not be imported:\n" + wide(e);
    } else if (!have) startNote = L"No settings were found next to this program.\n\nFor work on the machine, copy DobosenControl.exe into the folder of the original program (the one with 8940A1.dll and SysPara) and start it there.";

    prm.storeProfile();
    W lp = dir + L"DobosenControl.log";
    WIN32_FILE_ATTRIBUTE_DATA fa;
    if (GetFileAttributesExW(lp.c_str(), GetFileExInfoStandard, &fa) && fa.nFileSizeLow > 5000000) MoveFileExW(lp.c_str(), (lp + L".old").c_str(), MOVEFILE_REPLACE_EXISTING);
    logFile = _wfopen(lp.c_str(), L"ab");

    logLine(0, "program start 2.2");
    CardReport rep;
    rep.log = logLine;
    card = findAdtCard(dir.c_str(), prm.cardNo, rep);
    for (size_t i = 0; i < rep.lines.size(); i++) { logLine(0, "  " + rep.lines[i]); cardDetails += wide(rep.lines[i]) + L"\n"; }
    logLine(0, rep.info);
    cardInfo = wide(rep.info);
    simulated = !card;
    SetUnhandledExceptionFilter(crashed);
    if (simulated) card = new SimCard(realClock, prm);
    if (simulated) startNote += (startNote.empty() ? L"" : L"\n\n") + cardInfo + L"\n\n" + cardDetails + L"\nThe program now runs as a SIMULATION. Nothing will move.";
    ctl = new Controller(*card, realClock, prm, logLine, 0);

    HICON icon = LoadIconW(inst, MAKEINTRESOURCEW(1));
    ui::init(inst, icon);
    buildMenus();

    WNDCLASSW c = {};
    c.lpfnWndProc = wndProc; c.hInstance = inst; c.lpszClassName = L"DbxMain";
    c.hCursor = LoadCursor(0, IDC_ARROW); c.hIcon = icon;
    RegisterClassW(&c);
    c.lpfnWndProc = viewProc; c.lpszClassName = L"DbxView"; c.hCursor = LoadCursor(0, IDC_CROSS); c.style = CS_HREDRAW | CS_VREDRAW;
    RegisterClassW(&c);
    RECT work;
    SystemParametersInfoW(SPI_GETWORKAREA, 0, &work, 0);
    wnd = CreateWindowW(L"DbxMain", TITLE, WS_OVERLAPPEDWINDOW | WS_CLIPCHILDREN, work.left, work.top,
                        std::min(1280L, work.right - work.left), std::min(860L, work.bottom - work.top), 0, 0, inst, 0);
    buildWindow();
    view = CreateWindowW(L"DbxView", L"", WS_CHILD | WS_VISIBLE, 0, 0, 10, 10, wnd, 0, inst, 0);
    layout();
    DragAcceptFiles(wnd, TRUE);
    // Running as administrator, Windows 7 blocks files dropped from the desktop unless allowed.
    typedef BOOL(WINAPI * Filter)(UINT, DWORD);
    Filter allow = (Filter)(void*)GetProcAddress(GetModuleHandleW(L"user32.dll"), "ChangeWindowMessageFilter");
    if (allow) { allow(WM_DROPFILES, 1); allow(WM_COPYDATA, 1); allow(0x0049, 1); }
    ShowWindow(wnd, show);
    ui::onEscape = escape;
    ctl->enableButtons(true);
    ctl->start();
    SetTimer(wnd, 1, 80, 0);

    int argc = 0;
    LPWSTR* argv = CommandLineToArgvW(GetCommandLineW(), &argc);
    if (!startNote.empty()) info(startNote, simulated ? MB_ICONWARNING : MB_ICONINFORMATION);
    if (simulated && rep.needSetup && !rep.setup.empty() &&
        ask(L"Start the ADTECH driver setup now?\n\n" + rep.setup + L"\n\nThis program closes. Click through the setup, restart the PC, then start this program again.", L"Start setup", L"Not now")) {
        ShellExecuteW(wnd, L"open", rep.setup.c_str(), 0, 0, SW_SHOW);
        PostMessageW(wnd, WM_CLOSE, 0, 0);
    }
    if (argc > 1) loadDrawing(argv[1]);

    MSG m;
    while (GetMessageW(&m, 0, 0, 0) > 0) {
        if (m.message == WM_KEYDOWN) {
            if (m.wParam == VK_ESCAPE) { ctl->stop(); continue; }
            if (m.wParam == VK_F1) { command(ID_HELPTEXT); continue; }
            if (m.wParam == 'O' && GetKeyState(VK_CONTROL) < 0) { command(ID_OPEN); continue; }
        }
        if (!IsDialogMessageW(wnd, &m)) { TranslateMessage(&m); DispatchMessageW(&m); }
    }
    ctl->shutdown();
    logLine(0, "program end");
    if (logFile) fclose(logFile);
    delete ctl;
    delete card;
    timeEndPeriod(1);
    return 0;
}
