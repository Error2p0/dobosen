// Dobosen Control - user interface.
#include "../core/geometry.h"
#include "../core/planner.h"
#include "../machine/controller.h"
#include "../machine/simcard.h"
#include <windows.h>
#include <windowsx.h>
#include <commctrl.h>
#include <commdlg.h>
#include <shellapi.h>
#include <mmsystem.h>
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
    ID_SPINDLE, ID_ANGLE, ID_BEND, ID_TESTSLOT, ID_STRIP, ID_STRIPSET
};
static const wchar_t* TITLE = L"Dobosen Control";
static HINSTANCE inst;
static HWND wnd, view;
static HFONT font, bold, big;
static Params prm;
static RealClock realClock;
static Card* card;
static Controller* ctl;
static bool simulated;
static W dir, cardInfo, cardDetails, fileName;
static FILE* logFile;
static Drawing base, drawing;          // as loaded, and scaled
static std::vector<int> chosen;        // selected contours in working order
static Job job;
static std::vector<ControlPath> jobPaths;
static int copies = 1;
static Status shown;
static bool jobRunning;
static double lastFeed, encBefore;
static bool buttonsOn = true;

static void logLine(void*, const std::string& s) {
    if (!logFile) return;
    SYSTEMTIME t;
    GetLocalTime(&t);
    fprintf(logFile, "%04d-%02d-%02d %02d:%02d:%02d  %s\r\n", t.wYear, t.wMonth, t.wDay, t.wHour, t.wMinute, t.wSecond, s.c_str());
    fflush(logFile);
}
static void info(const W& s, UINT icon = MB_ICONINFORMATION) { MessageBoxW(wnd, s.c_str(), TITLE, MB_OK | icon); }
static bool ask(const W& s) { return MessageBoxW(wnd, s.c_str(), TITLE, MB_YESNO | MB_ICONQUESTION) == IDYES; }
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

struct Prompt { W title, text, value; bool ok; HWND edit; };
static LRESULT CALLBACK promptProc(HWND h, UINT m, WPARAM w, LPARAM l) {
    Prompt* p = (Prompt*)GetWindowLongPtrW(h, GWLP_USERDATA);
    if (m == WM_COMMAND && (LOWORD(w) == IDOK || LOWORD(w) == IDCANCEL)) {
        if (LOWORD(w) == IDOK) {
            wchar_t b[256];
            GetWindowTextW(p->edit, b, 256);
            p->value = b;
            p->ok = true;
        }
        DestroyWindow(h);
        return 0;
    }
    if (m == WM_CLOSE) { DestroyWindow(h); return 0; }
    return DefWindowProcW(h, m, w, l);
}
static bool prompt(HWND owner, const W& title, const W& text, W& value) {
    static bool reg = false;
    if (!reg) {
        WNDCLASSW c = {};
        c.lpfnWndProc = promptProc; c.hInstance = inst; c.lpszClassName = L"DbxPrompt";
        c.hbrBackground = (HBRUSH)(COLOR_BTNFACE + 1); c.hCursor = LoadCursor(0, IDC_ARROW);
        RegisterClassW(&c);
        reg = true;
    }
    Prompt p = {title, text, value, false, 0};
    RECT r;
    GetWindowRect(owner, &r);
    HWND h = CreateWindowExW(WS_EX_DLGMODALFRAME, L"DbxPrompt", title.c_str(), WS_POPUP | WS_CAPTION | WS_SYSMENU,
                             (r.left + r.right) / 2 - 210, (r.top + r.bottom) / 2 - 90, 420, 190, owner, 0, inst, 0);
    SetWindowLongPtrW(h, GWLP_USERDATA, (LONG_PTR)&p);
    HWND s = CreateWindowW(L"STATIC", text.c_str(), WS_CHILD | WS_VISIBLE, 14, 12, 380, 66, h, 0, inst, 0);
    p.edit = CreateWindowExW(WS_EX_CLIENTEDGE, L"EDIT", value.c_str(), WS_CHILD | WS_VISIBLE | WS_TABSTOP | ES_AUTOHSCROLL, 14, 82, 380, 24, h, 0, inst, 0);
    HWND a = CreateWindowW(L"BUTTON", L"OK", WS_CHILD | WS_VISIBLE | WS_TABSTOP | BS_DEFPUSHBUTTON, 214, 118, 85, 28, h, (HMENU)IDOK, inst, 0);
    HWND b = CreateWindowW(L"BUTTON", L"Cancel", WS_CHILD | WS_VISIBLE | WS_TABSTOP, 309, 118, 85, 28, h, (HMENU)IDCANCEL, inst, 0);
    HWND all[] = {s, p.edit, a, b};
    for (int i = 0; i < 4; i++) SendMessageW(all[i], WM_SETFONT, (WPARAM)font, 0);
    EnableWindow(owner, FALSE);
    ShowWindow(h, SW_SHOW);
    SetFocus(p.edit);
    SendMessageW(p.edit, EM_SETSEL, 0, -1);
    MSG m;
    while (IsWindow(h)) {
        if (GetMessageW(&m, 0, 0, 0) <= 0) { PostQuitMessage(0); break; }
        if (!IsDialogMessageW(h, &m)) { TranslateMessage(&m); DispatchMessageW(&m); }
        if (!IsWindow(h)) break;
    }
    EnableWindow(owner, TRUE);
    SetForegroundWindow(owner);
    value = p.value;
    return p.ok;
}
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
        info(L"Please enter a number.", MB_ICONWARNING);
    }
    return false;
}

static void rescale();
static void showProfiles() {
    SendDlgItemMessageW(wnd, ID_STRIP, CB_RESETCONTENT, 0, 0);
    for (size_t i = 0; i < prm.profiles.size(); i++)
        SendDlgItemMessageW(wnd, ID_STRIP, CB_ADDSTRING, 0, (LPARAM)fromUtf8(prm.profiles[i].name).c_str());
    SendDlgItemMessageW(wnd, ID_STRIP, CB_SETCURSEL, prm.current, 0);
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
    if (!e.empty()) { MessageBoxW(owner, wide(e).c_str(), TITLE, MB_OK | MB_ICONWARNING); return false; }
    Params n = p;
    n.storeProfile();
    Command c(CMD_PARAMS);
    c.params = n;
    if (!post(c)) { MessageBoxW(owner, L"The machine is busy. Try again when it has stopped.", TITLE, MB_OK | MB_ICONWARNING); return false; }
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
static bool setDone, setOk;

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
static LRESULT CALLBACK settingsProc(HWND h, UINT m, WPARAM w, LPARAM l) {
    if (m == WM_NOTIFY && ((NMHDR*)l)->hwndFrom == setList && ((NMHDR*)l)->code == NM_DBLCLK)
        editSetting(h, ((NMITEMACTIVATE*)l)->iItem);
    if (m == WM_COMMAND) {
        if (LOWORD(w) == 3) editSetting(h, ListView_GetNextItem(setList, -1, LVNI_SELECTED));
        if (LOWORD(w) == IDOK && applySettings(edited, h)) { setDone = setOk = true; }
        if (LOWORD(w) == IDCANCEL) setDone = true;
    }
    if (m == WM_CLOSE) { setDone = true; return 0; }
    return DefWindowProcW(h, m, w, l);
}
static void settingsDialog() {
    static bool reg = false;
    if (!reg) {
        WNDCLASSW c = {};
        c.lpfnWndProc = settingsProc; c.hInstance = inst; c.lpszClassName = L"DbxSettings";
        c.hbrBackground = (HBRUSH)(COLOR_BTNFACE + 1); c.hCursor = LoadCursor(0, IDC_ARROW);
        RegisterClassW(&c);
        reg = true;
    }
    edited = prm;
    setDone = setOk = false;
    RECT r;
    GetWindowRect(wnd, &r);
    HWND h = CreateWindowExW(WS_EX_DLGMODALFRAME, L"DbxSettings", L"Machine settings (experts)", WS_POPUP | WS_CAPTION | WS_SYSMENU,
                             (r.left + r.right) / 2 - 310, (r.top + r.bottom) / 2 - 290, 620, 580, wnd, 0, inst, 0);
    setList = CreateWindowExW(WS_EX_CLIENTEDGE, WC_LISTVIEWW, L"", WS_CHILD | WS_VISIBLE | WS_TABSTOP | LVS_REPORT | LVS_SINGLESEL | LVS_SHOWSELALWAYS,
                              10, 10, 594, 480, h, (HMENU)2, inst, 0);
    ListView_SetExtendedListViewStyle(setList, LVS_EX_FULLROWSELECT | LVS_EX_GRIDLINES);
    const wchar_t* cols[] = {L"Setting", L"Value", L"Unit"};
    int widths[] = {340, 140, 85};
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
    HWND b[3] = {CreateWindowW(L"BUTTON", L"Change...", WS_CHILD | WS_VISIBLE | WS_TABSTOP, 10, 502, 110, 30, h, (HMENU)3, inst, 0),
                 CreateWindowW(L"BUTTON", L"Save", WS_CHILD | WS_VISIBLE | WS_TABSTOP, 384, 502, 105, 30, h, (HMENU)IDOK, inst, 0),
                 CreateWindowW(L"BUTTON", L"Cancel", WS_CHILD | WS_VISIBLE | WS_TABSTOP, 499, 502, 105, 30, h, (HMENU)IDCANCEL, inst, 0)};
    SendMessageW(setList, WM_SETFONT, (WPARAM)font, 0);
    for (int i = 0; i < 3; i++) SendMessageW(b[i], WM_SETFONT, (WPARAM)font, 0);
    EnableWindow(wnd, FALSE);
    ShowWindow(h, SW_SHOW);
    MSG m;
    while (!setDone && GetMessageW(&m, 0, 0, 0) > 0)
        if (!IsDialogMessageW(h, &m)) { TranslateMessage(&m); DispatchMessageW(&m); }
    EnableWindow(wnd, TRUE);
    DestroyWindow(h);
    SetForegroundWindow(wnd);
}


// Everyday settings of the selected strip.
enum { F_NAME = 20, F_THICK, F_WIDTH, F_POSITION, F_OFFSET, F_CORNER, F_FEED, F_TRAVEL, F_CUTSPEED, F_PASSES, F_SLOTANG, F_SWING,
       F_SWINGMAX, F_INSIDE, F_HOLES, F_LEFT, F_RIGHT, F_NEW, F_DELETE };
static HWND sd;
static bool sdDone;
static Params sdp;

static HWND sdAdd(const wchar_t* cls, const W& t, int id, int x, int y, int w, int h, DWORD style = 0, HFONT f = 0) {
    bool ed = !wcscmp(cls, L"EDIT");
    HWND c = CreateWindowExW(ed ? WS_EX_CLIENTEDGE : 0, cls, t.c_str(), WS_CHILD | WS_VISIBLE | style | (id ? WS_TABSTOP : 0) | (ed ? ES_AUTOHSCROLL : 0),
                             x, y, w, h, sd, (HMENU)(INT_PTR)id, inst, 0);
    SendMessageW(c, WM_SETFONT, (WPARAM)(f ? f : font), 0);
    return c;
}
static void sdSet(int id, double d) { SetDlgItemTextW(sd, id, fmt(L"%.5g", d).c_str()); }
static int sdSel(int id) { return (int)SendDlgItemMessageW(sd, id, CB_GETCURSEL, 0, 0); }
static void sdFill() {
    const Params& p = sdp;
    SetDlgItemTextW(sd, F_NAME, fromUtf8(p.profiles[p.current].name).c_str());
    sdSet(F_THICK, p.thickness); sdSet(F_WIDTH, p.width); sdSet(F_OFFSET, p.offset); sdSet(F_CORNER, p.cornerComp);
    sdSet(F_FEED, p[X_AUTOV]); sdSet(F_TRAVEL, p[DOWN_STROKE]); sdSet(F_CUTSPEED, p.cutSpeed); sdSet(F_PASSES, p[TIMES]);
    sdSet(F_SLOTANG, p[SLOT_ANG]); sdSet(F_SWINGMAX, p[FSWING_MAX] > 0 ? p[FSWING_MAX] : 14.5);
    sdSet(F_LEFT, p[K_POSCONT] * 100); sdSet(F_RIGHT, p[K_NEGCONT] * 100);
    CheckDlgButton(sd, F_SWING, p[FSWING_MODE] < .5 && p[FSWING_MAX] > 0 ? BST_CHECKED : BST_UNCHECKED);
    SendDlgItemMessageW(sd, F_POSITION, CB_SETCURSEL, 0, 0);
    SendDlgItemMessageW(sd, F_INSIDE, CB_SETCURSEL, p[SLOT_CTL] > .5 ? 1 : 0, 0);
    SendDlgItemMessageW(sd, F_HOLES, CB_SETCURSEL, p.holesClockwise > .5 ? 1 : 0, 0);
}
// Takes one number from the window; complains and returns false when it makes no sense.
static bool sdGet(int id, const wchar_t* name, double lo, double hi, double& out) {
    wchar_t b[64];
    GetDlgItemTextW(sd, id, b, 64);
    double d;
    if (toNumber(b, d) && d >= lo && d <= hi) { out = d; return true; }
    MessageBoxW(sd, (W(name) + fmt(L": please enter a value from %.4g to %.4g.", lo, hi)).c_str(), TITLE, MB_OK | MB_ICONWARNING);
    SetFocus(GetDlgItem(sd, id));
    return false;
}
static bool sdRead() {
    Params p = sdp;
    double left, right, max, travel;
    if (!sdGet(F_THICK, L"Thickness", 0, 5, p.thickness) || !sdGet(F_WIDTH, L"Width", 0, 200, p.width) ||
        !sdGet(F_OFFSET, L"Offset", -10, 10, p.offset) || !sdGet(F_CORNER, L"Extra length per corner", -5, 5, p.cornerComp) ||
        !sdGet(F_FEED, L"Feed speed", 300, 12000, p.v[X_AUTOV]) || !sdGet(F_TRAVEL, L"Cutter travel", 10, 185, travel) ||
        !sdGet(F_CUTSPEED, L"Cutting speed", 300, 30000, p.cutSpeed) || !sdGet(F_PASSES, L"Passes", 1, 5, p.v[TIMES]) ||
        !sdGet(F_SLOTANG, L"Slot corners sharper than", 5, 60, p.v[SLOT_ANG]) || !sdGet(F_SWINGMAX, L"Largest swing", 0, 30, max) ||
        !sdGet(F_LEFT, L"Left bends", 50, 150, left) || !sdGet(F_RIGHT, L"Right bends", 50, 150, right)) return false;
    p.v[TIMES] = std::floor(p[TIMES] + .5);
    p.v[DOWN_STROKE] = p.v[BACK_DOWN_STROKE] = travel;
    bool swing = IsDlgButtonChecked(sd, F_SWING) == BST_CHECKED;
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
    if (!e.empty()) { MessageBoxW(sd, wide(e).c_str(), TITLE, MB_OK | MB_ICONWARNING); return false; }
    p.storeProfile();
    sdp = p;
    return true;
}
static LRESULT CALLBACK stripProc(HWND h, UINT m, WPARAM w, LPARAM l) {
    if (m == WM_CTLCOLORSTATIC) { SetBkMode((HDC)w, TRANSPARENT); return (LRESULT)GetSysColorBrush(COLOR_BTNFACE); }
    if (m == WM_COMMAND) {
        int id = LOWORD(w);
        if (id == F_POSITION && HIWORD(w) == CBN_SELCHANGE) {
            int k = sdSel(F_POSITION);
            double t = 0;
            if (k > 0 && k != 2 && (!sdGet(F_THICK, L"Thickness", 0.1, 5, t))) SendDlgItemMessageW(sd, F_POSITION, CB_SETCURSEL, 0, 0);
            else if (k > 0) sdSet(F_OFFSET, k == 1 ? t / 2 : k == 2 ? 0 : -t / 2);
        } else if (id == IDOK) {
            if (sdRead() && applySettings(sdp, sd)) sdDone = true;
        } else if (id == IDCANCEL) sdDone = true;
        else if (id == F_NEW && sdRead()) {
            W n = L"New strip";
            if (prompt(sd, L"New strip", L"Name of the new strip, for example \"Flat 0.8 x 80\".\nIt starts as a copy of the present one.", n) && !n.empty()) {
                sdp.addProfile(toUtf8(n));
                sdFill();
            }
        } else if (id == F_DELETE) {
            if (sdp.profiles.size() < 2) MessageBoxW(sd, L"The last strip cannot be deleted.", TITLE, MB_OK | MB_ICONINFORMATION);
            else if (MessageBoxW(sd, (L"Delete \"" + fromUtf8(sdp.profiles[sdp.current].name) + L"\"?").c_str(), TITLE, MB_YESNO | MB_ICONQUESTION | MB_DEFBUTTON2) == IDYES) {
                sdp.removeProfile(sdp.current);
                sdFill();
            }
        }
        return 0;
    }
    if (m == WM_CLOSE) { sdDone = true; return 0; }
    return DefWindowProcW(h, m, w, l);
}
static void stripDialog() {
    static bool reg = false;
    if (!reg) {
        WNDCLASSW c = {};
        c.lpfnWndProc = stripProc; c.hInstance = inst; c.lpszClassName = L"DbxStrip";
        c.hbrBackground = (HBRUSH)(COLOR_BTNFACE + 1); c.hCursor = LoadCursor(0, IDC_ARROW);
        RegisterClassW(&c);
        reg = true;
    }
    sdp = prm;
    sdp.storeProfile();
    sdDone = false;
    RECT r, f = {0, 0, 660, 512};
    GetWindowRect(wnd, &r);
    const DWORD st = WS_POPUP | WS_CAPTION | WS_SYSMENU;
    AdjustWindowRectEx(&f, st, FALSE, WS_EX_DLGMODALFRAME);
    int fw = f.right - f.left, fh = f.bottom - f.top;
    sd = CreateWindowExW(WS_EX_DLGMODALFRAME, L"DbxStrip", L"Strip and cut settings", st, std::max(0L, (r.left + r.right - fw) / 2),
                         std::max(0L, (r.top + r.bottom - fh) / 2), fw, fh, wnd, 0, inst, 0);
    struct Row { int col, y, id; const wchar_t* label; const wchar_t* unit; };
    static const Row rows[] = {
        {0, 66, F_THICK, L"Thickness", L"mm"}, {0, 94, F_WIDTH, L"Width (letter depth)", L"mm"},
        {0, 150, F_OFFSET, L"Offset from the line", L"mm"}, {0, 178, F_CORNER, L"Extra length per corner", L"mm"},
        {0, 206, F_FEED, L"Feed speed", L"mm/min"},
        {1, 66, F_TRAVEL, L"Cutter travel (down)", L"mm"}, {1, 94, F_CUTSPEED, L"Cutting speed (down)", L"mm/min"},
        {1, 122, F_PASSES, L"Passes per slot", L""}, {1, 150, F_SLOTANG, L"Slot corners sharper than", L"deg"},
        {1, 206, F_SWINGMAX, L"Largest swing", L"deg"},
        {0, 322, F_LEFT, L"Left bends", L"%"}, {0, 350, F_RIGHT, L"Right bends", L"%"}};
    const int cx[] = {14, 342};
    sdAdd(L"STATIC", L"Strip", 0, 14, 12, 40, 18, 0, bold);
    sdAdd(L"EDIT", L"", F_NAME, 60, 9, 250, 23);
    sdAdd(L"BUTTON", L"New strip...", F_NEW, 342, 8, 146, 25);
    sdAdd(L"BUTTON", L"Delete this strip", F_DELETE, 498, 8, 146, 25);
    sdAdd(L"STATIC", L"Material", 0, 14, 44, 200, 18, 0, bold);
    sdAdd(L"STATIC", L"Slots", 0, 342, 44, 200, 18, 0, bold);
    for (size_t i = 0; i < sizeof rows / sizeof rows[0]; i++) {
        sdAdd(L"STATIC", rows[i].label, 0, cx[rows[i].col], rows[i].y + 3, 160, 18);
        sdAdd(L"EDIT", L"", rows[i].id, cx[rows[i].col] + 164, rows[i].y, 76, 22);
        sdAdd(L"STATIC", rows[i].unit, 0, cx[rows[i].col] + 246, rows[i].y + 3, 54, 18);
    }
    const DWORD dd = CBS_DROPDOWNLIST | WS_VSCROLL;
    sdAdd(L"STATIC", L"Strip lies", 0, 14, 125, 90, 18);
    sdAdd(L"COMBOBOX", L"", F_POSITION, 110, 122, 200, 160, dd);
    const wchar_t* pos[] = {L"as the offset below says", L"outside the drawn line", L"centred on the line", L"inside the drawn line"};
    for (int i = 0; i < 4; i++) SendDlgItemMessageW(sd, F_POSITION, CB_ADDSTRING, 0, (LPARAM)pos[i]);
    sdAdd(L"BUTTON", L"Swing the cutter to open sharp corners", F_SWING, 342, 178, 300, 22, BS_AUTOCHECKBOX);
    sdAdd(L"STATIC", L"Inside corners", 0, 342, 237, 100, 18);
    sdAdd(L"COMBOBOX", L"", F_INSIDE, 442, 234, 202, 120, dd);
    SendDlgItemMessageW(sd, F_INSIDE, CB_ADDSTRING, 0, (LPARAM)L"from the back (turns 180 deg)");
    SendDlgItemMessageW(sd, F_INSIDE, CB_ADDSTRING, 0, (LPARAM)L"from the front");
    sdAdd(L"STATIC", L"Holes run", 0, 342, 265, 100, 18);
    sdAdd(L"COMBOBOX", L"", F_HOLES, 442, 262, 202, 120, dd);
    SendDlgItemMessageW(sd, F_HOLES, CB_ADDSTRING, 0, (LPARAM)L"like outlines");
    SendDlgItemMessageW(sd, F_HOLES, CB_ADDSTRING, 0, (LPARAM)L"the other way round");
    sdAdd(L"STATIC", L"Bend strength", 0, 14, 300, 200, 18, 0, bold);
    sdAdd(L"STATIC", L"100 % = as delivered. More bends tighter.\nMake a test arc (menu Test), then enter the result there: the program works out these values.",
          0, 342, 322, 302, 50);
    sdAdd(L"STATIC", L"Cut depth", 0, 14, 390, 200, 18, 0, bold);
    sdAdd(L"STATIC", L"How deep the cutter goes into the metal is set by hand on the cutter itself: this machine has no motor for it. "
                     L"Adjust it for every thickness, cut a \"Test slot\", fold it, and adjust again. The slot must leave a thin skin that folds without breaking.",
          0, 14, 410, 630, 48);
    sdAdd(L"BUTTON", L"Save", IDOK, 424, 472, 105, 30, BS_DEFPUSHBUTTON);
    sdAdd(L"BUTTON", L"Cancel", IDCANCEL, 539, 472, 105, 30);
    sdFill();
    EnableWindow(wnd, FALSE);
    ShowWindow(sd, SW_SHOW);
    SetFocus(GetDlgItem(sd, F_THICK));
    MSG m;
    while (!sdDone && GetMessageW(&m, 0, 0, 0) > 0)
        if (!IsDialogMessageW(sd, &m)) { TranslateMessage(&m); DispatchMessageW(&m); }
    EnableWindow(wnd, TRUE);
    DestroyWindow(sd);
    SetForegroundWindow(wnd);
}

// ------------------------------------------------------------- drawing window

static double vs = 1, vx, vy;          // view scale and origin
static POINT toView(Pt p) { POINT r = {(LONG)std::lround(vx + p.x * vs), (LONG)std::lround(vy - p.y * vs)}; return r; }
static const int STRIP_H = 64;

static void fitView(const RECT& r) {
    double x0 = 1e18, y0 = 1e18, x1 = -1e18, y1 = -1e18;
    for (size_t i = 0; i < drawing.contours.size(); i++)
        for (size_t k = 0; k < drawing.contours[i].pts.size(); k++) {
            Pt p = drawing.contours[i].pts[k];
            x0 = std::min(x0, p.x); x1 = std::max(x1, p.x); y0 = std::min(y0, p.y); y1 = std::max(y1, p.y);
        }
    if (x1 < x0) return;
    double w = r.right - 60, h = r.bottom - STRIP_H - 60;
    vs = std::min(w / std::max(1., x1 - x0), h / std::max(1., y1 - y0));
    vx = r.right / 2.0 - (x0 + x1) / 2 * vs;
    vy = (r.bottom - STRIP_H) / 2.0 + (y0 + y1) / 2 * vs;
}
static void textAt(HDC d, int x, int y, const W& s, COLORREF c, HFONT f, UINT align = TA_LEFT) {
    SelectObject(d, f);
    SetTextColor(d, c);
    SetTextAlign(d, align);
    TextOutW(d, x, y, s.c_str(), (int)s.size());
}
static void dot(HDC d, POINT p, int r, COLORREF c) {
    HBRUSH b = CreateSolidBrush(c);
    HGDIOBJ o = SelectObject(d, b), q = SelectObject(d, GetStockObject(NULL_PEN));
    Ellipse(d, p.x - r, p.y - r, p.x + r + 1, p.y + r + 1);
    SelectObject(d, o); SelectObject(d, q);
    DeleteObject(b);
}
static void line(HDC d, const std::vector<POINT>& p, int w, COLORREF c) {
    if (p.size() < 2) return;
    HPEN n = CreatePen(PS_SOLID, w, c);
    HGDIOBJ o = SelectObject(d, n);
    Polyline(d, &p[0], (int)p.size());
    SelectObject(d, o);
    DeleteObject(n);
}
static const COLORREF C_FRONT = RGB(214, 69, 65), C_BACK = RGB(142, 68, 173), C_SEL = RGB(33, 105, 178),
                      C_GREY = RGB(170, 176, 182), C_DONE = RGB(39, 156, 84), C_TEXT = RGB(45, 52, 60);

static void paintView(HDC d, const RECT& r) {
    FillRect(d, &r, (HBRUSH)GetStockObject(WHITE_BRUSH));
    SetBkMode(d, TRANSPARENT);
    if (drawing.contours.empty()) {
        textAt(d, r.right / 2, r.bottom / 2 - 40, L"Open a DXF or PLT drawing to begin", C_TEXT, big, TA_CENTER);
        textAt(d, r.right / 2, r.bottom / 2, L"File > Open drawing, or drop the file here", C_GREY, font, TA_CENTER);
        return;
    }
    fitView(r);
    for (size_t i = 0; i < drawing.contours.size(); i++) {
        const Contour& c = drawing.contours[i];
        bool sel = std::find(chosen.begin(), chosen.end(), (int)i) != chosen.end();
        std::vector<POINT> p;
        for (size_t k = 0; k < c.pts.size(); k++) p.push_back(toView(c.pts[k]));
        if (c.closed) p.push_back(p[0]);
        line(d, p, sel ? 2 : 1, sel ? C_SEL : C_GREY);
    }
    size_t n = chosen.size();
    double feed = jobRunning ? shown.feed : -1;
    for (size_t k = 0; k < jobPaths.size() && k < job.pieceStart.size(); k++) {
        const ControlPath& c = jobPaths[k];
        if (feed > job.pieceStart[k]) {   // already past the cutter
            double todo = (feed - job.pieceStart[k]) / job.pieceLength[k], total = 0, done = 0;
            for (size_t i = 1; i < c.pts.size(); i++) total += dist(c.pts[i - 1].p, c.pts[i].p);
            std::vector<POINT> p(1, toView(c.pts[0].p));
            for (size_t i = 1; i < c.pts.size() && done < todo * total; i++) {
                done += dist(c.pts[i - 1].p, c.pts[i].p);
                p.push_back(toView(c.pts[i].p));
            }
            line(d, p, 4, C_DONE);
        }
        if (k >= n) continue;
        for (size_t i = 0; i + 1 < c.pts.size(); i++) {
            if (!c.pts[i].corner) continue;
            double t = i ? turnDeg(c.pts[i - 1].p, c.pts[i].p, c.pts[i + 1].p) : c.endTurn;
            dot(d, toView(c.pts[i].p), 4, t < 0 && i ? C_BACK : C_FRONT);
        }
        // Start point, direction and working order.
        POINT a = toView(c.pts[0].p), b = toView(c.pts[1].p);
        double dx = b.x - a.x, dy = b.y - a.y, l = std::sqrt(dx * dx + dy * dy);
        if (l < 1) { dx = 1; dy = 0; l = 1; }
        dx /= l; dy /= l;
        dot(d, a, 7, C_DONE);
        std::vector<POINT> ar(5);
        ar[0] = a;
        ar[1].x = ar[3].x = (LONG)(a.x + dx * 30); ar[1].y = ar[3].y = (LONG)(a.y + dy * 30);
        ar[2].x = (LONG)(a.x + dx * 21 - dy * 6); ar[2].y = (LONG)(a.y + dy * 21 + dx * 6);
        ar[4].x = (LONG)(a.x + dx * 21 + dy * 6); ar[4].y = (LONG)(a.y + dy * 21 - dx * 6);
        line(d, ar, 2, C_DONE);
        textAt(d, a.x + 10, a.y - 24, fmt(L"%.0f", k + 1), C_DONE, bold);
    }
    // The strip, unrolled.
    int y = r.bottom - STRIP_H + 22, x0 = 16, x1 = r.right - 16;
    HPEN gp = CreatePen(PS_SOLID, 1, RGB(222, 226, 230));
    HGDIOBJ op = SelectObject(d, gp);
    MoveToEx(d, 0, r.bottom - STRIP_H, 0); LineTo(d, r.right, r.bottom - STRIP_H);
    SelectObject(d, op); DeleteObject(gp);
    if (job.pieceStart.empty() || job.stripLength <= 0) return;
    double s = (x1 - x0) / (job.stripLength + prm[BEND_DIST]);
    textAt(d, x0, r.bottom - STRIP_H + 3, L"Strip:  red = slot from the front   purple = slot from the back   line = cutter now", RGB(120, 128, 136), font);
    for (size_t k = 0; k < job.pieceStart.size(); k++) {
        RECT q = {(LONG)(x0 + job.pieceStart[k] * s), y, (LONG)(x0 + (job.pieceStart[k] + job.pieceLength[k]) * s), y + 24};
        HBRUSH b = CreateSolidBrush(RGB(205, 222, 240));
        FillRect(d, &q, b);
        DeleteObject(b);
    }
    for (size_t i = 0; i < job.slots.size(); i++) {
        int x = (int)(x0 + job.slots[i].x * s);
        std::vector<POINT> p(2);
        p[0].x = p[1].x = x; p[0].y = y; p[1].y = y + 24;
        line(d, p, 2, job.slots[i].back ? C_BACK : C_FRONT);
    }
    if (feed >= 0) {
        std::vector<POINT> p(2);
        p[0].x = p[1].x = (LONG)(x0 + std::min(feed, job.stripLength + prm[BEND_DIST]) * s); p[0].y = y - 4; p[1].y = y + 30;
        line(d, p, 3, C_DONE);
    }
}

static int hitContour(int mx, int my, size_t* vertex) {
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
            if (e < best) { best = e; hit = (int)i; if (vertex) *vertex = t < .5 ? k : (k + 1) % n; }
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
// Changes of start and direction go into the unscaled drawing, so that they survive rescaling.
static void changeContour(int i, void (*f)(Contour&, size_t), size_t arg) { f(base.contours[i], arg); rescale(); replan(); }
static void doReverse(Contour& c, size_t) { reverseContour(c); }
static void doStart(Contour& c, size_t i) { setStart(c, i); }
static bool isCorner(const Contour& c, size_t i) {
    size_t n = c.pts.size();
    return std::fabs(turnDeg(c.pts[(i + n - 1) % n], c.pts[i], c.pts[(i + 1) % n])) >= prm[SLOT_ANG];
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
            int i = hitContour(GET_X_LPARAM(l), GET_Y_LPARAM(l), 0);
            if (i < 0 || !editable()) return 0;
            std::vector<int>::iterator it = std::find(chosen.begin(), chosen.end(), i);
            if (it == chosen.end()) chosen.push_back(i); else chosen.erase(it);
            replan();
            return 0;
        }
        case WM_RBUTTONDOWN: {
            size_t v = 0;
            int i = hitContour(GET_X_LPARAM(l), GET_Y_LPARAM(l), &v);
            if (i < 0 || !drawing.contours[i].closed || !editable()) return 0;
            const Contour& c = drawing.contours[i];   // prefer a corner close to the click
            POINT a = toView(c.pts[v]);
            double best = 25;
            size_t n = v;
            for (size_t k = 0; k < c.pts.size(); k++) {
                POINT q = toView(c.pts[k]);
                double e = std::sqrt(std::pow(q.x - a.x, 2.) + std::pow(q.y - a.y, 2.));
                if (e < best && isCorner(c, k)) { best = e; n = k; }
            }
            changeContour(i, doStart, n);
            return 0;
        }
        case WM_DROPFILES: return SendMessageW(wnd, m, w, l);
    }
    return DefWindowProcW(h, m, w, l);
}

// ---------------------------------------------------------------- main window

static const int PANEL = 344, BAR = 76;
static WNDPROC buttonProc;

static double field(int id, double def) {
    wchar_t b[64];
    GetDlgItemTextW(wnd, id, b, 64);
    double d;
    return toNumber(b, d) ? d : def;
}
static HWND add(const wchar_t* cls, const wchar_t* text, int id, int x, int y, int w, int h, DWORD style = 0, HFONT f = 0) {
    bool edit = !wcscmp(cls, L"EDIT");
    HWND c = CreateWindowExW(edit ? WS_EX_CLIENTEDGE : 0, cls, text, WS_CHILD | WS_VISIBLE | style | (id ? WS_TABSTOP : 0) | (edit ? ES_AUTOHSCROLL : 0),
                             x, y, w, h, wnd, (HMENU)(INT_PTR)id, inst, 0);
    SendMessageW(c, WM_SETFONT, (WPARAM)(f ? f : font), 0);
    return c;
}

// Feed buttons run the strip only while they are held.
static LRESULT CALLBACK holdProc(HWND h, UINT m, WPARAM w, LPARAM l) {
    if (m == WM_LBUTTONDOWN) post(Command(CMD_JOG, GetDlgCtrlID(h) == ID_JOGF ? 1 : -1));
    if (m == WM_LBUTTONUP || m == WM_CAPTURECHANGED || m == WM_KILLFOCUS) ctl->jogRelease();
    if ((m == WM_KEYDOWN || m == WM_KEYUP) && (w == VK_SPACE || w == VK_RETURN)) return 0;
    return CallWindowProcW(buttonProc, h, m, w, l);
}

struct Placed { HWND h; int x, y, w, hgt; };
static std::vector<Placed> placed;     // x counted from the left edge of the panel
static void put(const wchar_t* cls, const wchar_t* text, int id, int x, int y, int w, int h, DWORD style = 0, HFONT f = 0) {
    Placed p = {add(cls, text, id, x, y, w, h, style, f), x, y, w, h};
    placed.push_back(p);
}
static void buildPanel() {
    put(L"BUTTON", L"Open drawing...", ID_OPEN, 16, 24, 104, 30);
    put(L"COMBOBOX", L"", ID_STRIP, 126, 28, 118, 200, CBS_DROPDOWNLIST | WS_VSCROLL);
    put(L"BUTTON", L"Settings...", ID_STRIPSET, 250, 24, 78, 30);
    showProfiles();
    put(L"STATIC", L"Scale", 0, 16, 64, 50, 18);
    put(L"EDIT", L"1", ID_SCALE, 70, 61, 70, 22);
    put(L"STATIC", L"Offset mm", 0, 170, 64, 76, 18);
    put(L"EDIT", fmt(L"%.6g", prm.offset).c_str(), ID_OFFSET, 258, 61, 70, 22);
    put(L"STATIC", L"Copies", 0, 16, 92, 50, 18);
    put(L"EDIT", L"1", ID_COPIES, 70, 89, 70, 22);
    put(L"STATIC", L"Gap mm", 0, 170, 92, 76, 18);
    put(L"EDIT", fmt(L"%.6g", prm.gap).c_str(), ID_GAP, 258, 89, 70, 22);
    put(L"BUTTON", L"Select all", ID_ALL, 16, 119, 152, 26);
    put(L"BUTTON", L"Select none", ID_NONE, 176, 119, 152, 26);
    put(L"BUTTON", L"Reverse direction", ID_REVERSE, 16, 149, 152, 26);
    put(L"BUTTON", L"Next start corner", ID_NEXTSTART, 176, 149, 152, 26);

    put(L"BUTTON", L"Home machine", ID_HOME, 16, 206, 312, 32, 0, bold);
    put(L"BUTTON", L"< Back (hold)", ID_JOGB, 16, 244, 152, 28);
    put(L"BUTTON", L"Feed (hold) >", ID_JOGF, 176, 244, 152, 28);
    put(L"EDIT", L"100", ID_DIST, 16, 279, 60, 22);
    put(L"STATIC", L"mm", 0, 81, 282, 26, 18);
    put(L"BUTTON", L"Feed", ID_FEEDBY, 110, 277, 58, 26);
    put(L"BUTTON", L"Retract strip", ID_RETRACT, 176, 277, 152, 26);
    put(L"BUTTON", L"Clamp", ID_CLAMP, 16, 308, 100, 26);
    put(L"BUTTON", L"Cutter motor", ID_SPINDLE, 122, 308, 100, 26);
    put(L"BUTTON", L"Test slot", ID_TESTSLOT, 228, 308, 100, 26);
    put(L"EDIT", L"0", ID_ANGLE, 16, 341, 60, 22);
    put(L"STATIC", L"deg", 0, 81, 344, 26, 18);
    put(L"BUTTON", L"Move bender", ID_BEND, 110, 339, 218, 26);

    put(L"BUTTON", L"START", ID_START, 16, 398, 204, 40, 0, big);
    put(L"BUTTON", L"Pause", ID_PAUSE, 228, 398, 100, 40);
    put(L"BUTTON", L"STOP   (Esc)", ID_STOP, 16, 444, 312, 44, BS_OWNERDRAW, big);
    int hold[] = {ID_JOGF, ID_JOGB};
    for (int i = 0; i < 2; i++)
        buttonProc = (WNDPROC)SetWindowLongPtrW(GetDlgItem(wnd, hold[i]), GWLP_WNDPROC, (LONG_PTR)holdProc);
}

static void layout() {
    RECT r;
    GetClientRect(wnd, &r);
    int left = std::max(200L, r.right - PANEL);
    MoveWindow(view, 0, 0, left, r.bottom - BAR, TRUE);
    for (size_t i = 0; i < placed.size(); i++)
        MoveWindow(placed[i].h, left + placed[i].x, placed[i].y, placed[i].w, placed[i].hgt, TRUE);
    InvalidateRect(wnd, 0, TRUE);
}

static void lamp(HDC d, int x, int y, const wchar_t* t, bool on, COLORREF c) {
    POINT p = {x + 6, y + 8};
    dot(d, p, 6, on ? c : RGB(205, 210, 215));
    textAt(d, x + 18, y, t, C_TEXT, font);
}
static void paintMain(HDC d, const RECT& r) {
    HBRUSH face = GetSysColorBrush(COLOR_BTNFACE);
    int left = std::max(200L, r.right - PANEL);
    RECT a = {left, 0, r.right, r.bottom}, b = {0, r.bottom - BAR, left, r.bottom};
    FillRect(d, &a, face);
    FillRect(d, &b, face);
    SetBkMode(d, TRANSPARENT);
    static const struct { const wchar_t* t; int y, h; } box[] = {{L"Drawing", 12, 170}, {L"Set up", 194, 180}, {L"Job", 386, 110}};
    for (int i = 0; i < 3; i++) {
        RECT f = {left + 6, box[i].y, left + 338, box[i].y + box[i].h};
        FrameRect(d, &f, GetSysColorBrush(COLOR_BTNSHADOW));
        SIZE z;
        SelectObject(d, bold);
        GetTextExtentPoint32W(d, box[i].t, (int)wcslen(box[i].t), &z);
        RECT g = {left + 14, box[i].y - 1, left + 22 + z.cx, box[i].y + 2};
        FillRect(d, &g, face);
        textAt(d, left + 18, box[i].y - 8, box[i].t, C_TEXT, bold);
    }
    // Message line.
    COLORREF c = shown.state == ST_FAULT ? RGB(190, 40, 40) : shown.state == ST_IDLE ? C_TEXT : RGB(20, 110, 60);
    int y = r.bottom - BAR + 8;
    RECT mr = {12, y, left - 12, y + 40};
    SelectObject(d, bold);
    SetTextColor(d, c);
    SetTextAlign(d, TA_LEFT);
    DrawTextW(d, wide(shown.message).c_str(), -1, &mr, DT_WORDBREAK | DT_NOPREFIX | DT_END_ELLIPSIS | DT_EDITCONTROL);
    W t = simulated ? L"SIMULATION - no machine connected" : wide("Machine: ") + cardInfo;
    textAt(d, 12, r.bottom - 24, t, simulated ? RGB(200, 100, 0) : RGB(90, 98, 106), simulated ? bold : font);
    if (shown.state == ST_RUNNING || shown.state == ST_PAUSED)
        textAt(d, left - 12, r.bottom - 24, fmt(L"Step %.0f of %.0f", shown.op + 1, shown.opCount), C_TEXT, font, TA_RIGHT);
    // Job summary and machine state in the panel.
    y = 502;
    int x = left + 16;
    if (!job.error.empty()) textAt(d, x, y, wide(job.error), RGB(190, 40, 40), font);
    else if (!job.pieceStart.empty())
        textAt(d, x, y, fmt(L"%.0f piece(s), %.0f slots, %.0f mm of strip", job.pieceStart.size(), job.slots.size(), job.stripLength + prm[BEND_DIST] + prm.gap), C_TEXT, font);
    else textAt(d, x, y, L"No contour selected", RGB(120, 128, 136), font);
    y += 20;
    RECT wr = {x, y, r.right - 10, y + 48};
    if (!job.warnings.empty()) {
        W all;
        for (size_t i = 0; i < job.warnings.size(); i++) if (all.find(wide(job.warnings[i])) == W::npos) all += (all.empty() ? L"" : L"  ") + wide(job.warnings[i]);
        SelectObject(d, font);
        SetTextColor(d, RGB(176, 96, 0));
        SetTextAlign(d, TA_LEFT);
        DrawTextW(d, all.c_str(), -1, &wr, DT_WORDBREAK | DT_NOPREFIX | DT_END_ELLIPSIS | DT_EDITCONTROL);
    }
    y += 54;
    textAt(d, x, y, fmt(L"Strip  %.2f mm", shown.pos[AX_FEED]), C_TEXT, font);
    textAt(d, x + 160, y, fmt(L"Encoder  %.2f mm", shown.encoder), C_TEXT, font);
    textAt(d, x, y + 18, fmt(L"Bender  %.2f deg", shown.pos[AX_BEND]), C_TEXT, font);
    textAt(d, x + 160, y + 18, fmt(L"Cutter  %.1f mm / %.1f deg", shown.pos[AX_LIFT], shown.pos[AX_SWING]), C_TEXT, font);
    y += 42;
    COLORREF g = C_DONE, o = RGB(230, 126, 34);
    lamp(d, x, y, L"Homed", shown.homed, g);
    lamp(d, x + 80, y, L"Clamped", (shown.inputs >> IN_CLAMPED) & 1, g);
    lamp(d, x + 166, y, L"Clamp valve", (shown.outputs >> OUT_CLAMP) & 1, o);
    lamp(d, x + 262, y, L"Motor", (shown.outputs >> OUT_SPINDLE) & 1, o);
    lamp(d, x, y + 20, L"Bender 0", (shown.inputs >> IN_BEND_HOME) & 1, g);
    lamp(d, x + 80, y + 20, L"Cutter 0", (shown.inputs >> IN_LIFT_HOME) & 1, g);
    lamp(d, x + 166, y + 20, L"Swing 0", (shown.inputs >> IN_SWING_HOME) & 1, g);
    lamp(d, x + 262, y + 20, L"Button", ((shown.inputs >> IN_BTN_FEED) & 3) != 0, g);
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
    if (!ask(s)) return;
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
    if (ask(s + L"\nUse these values?") && applySettings(p, wnd)) lastFeed = 0;
}

static double arcRadius;      // of the last test arc; negative = right bend
static void testArc(bool left) {
    if (!editable()) return;
    double r = prm[TEST_R];
    if (!promptNumber(wnd, left ? L"Test arc, left bend" : L"Test arc, right bend",
                      L"Radius of the test arc in mm. The piece is about 200 mm long.\nAfter making it, measure the radius and use Test > Enter test arc result.", r)) return;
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
    arcRadius = r * side;
    SetWindowTextW(wnd, (fmt(L"Test arc R%.4g - ", r) + TITLE).c_str());
    replan();
}
static void arcResult() {
    if (!editable()) return;
    if (arcRadius == 0) { info(L"Make a test arc first: Test > Test arc."); return; }
    double want = std::fabs(arcRadius), got = want;
    if (!promptNumber(wnd, L"Test arc result", fmt(L"The arc was meant to have a radius of %.4g mm.\nWhich radius did you measure, in mm? (Lay it on a drawn circle.)", want), got)) return;
    Params p = prm;
    bool left = arcRadius > 0;
    std::string e = applyArcResult(p, want, got, left);
    if (!e.empty()) { info(wide(e), MB_ICONWARNING); return; }
    ParamId k = left ? K_POSCONT : K_NEGCONT;
    if (ask(W(left ? L"Left" : L"Right") + fmt(L" bends: strength %.1f %% -> %.1f %%\n\nUse this for \"", prm[k] * 100, p[k] * 100) +
            fromUtf8(prm.profiles[prm.current].name) + L"\"? Then make another test arc to check."))
        applySettings(p, wnd);
}

static const wchar_t* HELP =
    L"1.  Home machine - after switching on, after a stop and after a fault.\n"
    L"2.  Open drawing (DXF or PLT, 1 unit = 1 mm; otherwise set Scale).\n"
    L"3.  Click the contours to make; the numbers show the order.\n"
    L"     Right-click sets the start point of a contour.\n"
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
            CheckMenuItem(GetMenu(wnd), ID_BUTTONS, buttonsOn ? MF_CHECKED : MF_UNCHECKED);
            break;
        case ID_TESTARC: testArc(true); break;
        case ID_TESTARCR: testArc(false); break;
        case ID_ARCRESULT: arcResult(); break;
        case ID_SWING0: post(Command(CMD_AXIS_TO, AX_SWING, 0)); break;
        case ID_SWING180:
            if (ask(L"This turns the cutter head to the back of the strip (180 degrees), as needed for inside corners.\n\nRemove the strip, watch the cutter, and be ready to press the emergency stop. Turn it now?"))
                post(Command(CMD_AXIS_TO, AX_SWING, 180));
            break;
        case ID_HELPTEXT: info(HELP); break;
        case ID_ABOUT: info(L"Dobosen Control 1.3\nfor the DBX-A130 / A130X with ADTECH ADT-8940A1 card\n\n" + cardInfo + L"\n\n" + cardDetails); break;
        case ID_ALL: if (editable()) { chosen.clear(); for (size_t i = 0; i < drawing.contours.size(); i++) chosen.push_back((int)i); replan(); } break;
        case ID_NONE: if (editable()) { chosen.clear(); replan(); } break;
        case ID_REVERSE: if (editable()) { for (size_t i = 0; i < chosen.size(); i++) doReverse(base.contours[chosen[i]], 0); rescale(); replan(); } break;
        case ID_NEXTSTART:
            if (!editable()) break;
            for (size_t i = 0; i < chosen.size(); i++) {
                Contour& c = base.contours[chosen[i]];
                for (size_t k = 1; c.closed && k < c.pts.size(); k++) if (isCorner(c, k)) { setStart(c, k); break; }
            }
            rescale(); replan();
            break;
        case ID_STRIP: {
            int m = (int)SendDlgItemMessageW(wnd, ID_STRIP, CB_GETCURSEL, 0, 0);
            if (m == prm.current) break;
            Params q = prm;
            q.selectProfile(m);
            if (!editable() || !applySettings(q, wnd)) SendDlgItemMessageW(wnd, ID_STRIP, CB_SETCURSEL, prm.current, 0);
            break;
        }
        case ID_STRIPSET: if (editable()) stripDialog(); break;
        case ID_START: startJob(); break;
        case ID_PAUSE: if (shown.state == ST_PAUSED) ctl->pause(false); else if (jobRunning) ctl->pause(true); break;
        case ID_STOP: ctl->stop(); break;
        case ID_HOME:
            if (simulated || ask(L"Home the machine?\n\nThe cutter goes up, the clamp opens, then the cutter swing and the bender move. Keep hands clear."))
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
            if (on || simulated || ask(L"Switch the cutter motor on?")) post(Command(CMD_OUTPUT, OUT_SPINDLE, !on));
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
    if (same) return;
    shown = s;
    RECT r;
    GetClientRect(wnd, &r);
    int left = std::max(200L, r.right - PANEL);
    RECT a = {left, 498, r.right, r.bottom}, b = {0, r.bottom - BAR, left, r.bottom};
    InvalidateRect(wnd, &a, FALSE);
    InvalidateRect(wnd, &b, FALSE);
    SetDlgItemTextW(wnd, ID_PAUSE, s.state == ST_PAUSED ? L"Continue" : L"Pause");
    SetDlgItemTextW(wnd, ID_CLAMP, (s.outputs >> OUT_CLAMP) & 1 ? L"Release clamp" : L"Clamp");
    SetDlgItemTextW(wnd, ID_SPINDLE, (s.outputs >> OUT_SPINDLE) & 1 ? L"Motor off" : L"Cutter motor");
}

static LRESULT CALLBACK wndProc(HWND h, UINT m, WPARAM w, LPARAM l) {
    switch (m) {
        case WM_SIZE: if (view) layout(); return 0;
        case WM_GETMINMAXINFO: ((MINMAXINFO*)l)->ptMinTrackSize.x = 900; ((MINMAXINFO*)l)->ptMinTrackSize.y = 710; return 0;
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
        case WM_CTLCOLORSTATIC: SetBkMode((HDC)w, TRANSPARENT); return (LRESULT)GetSysColorBrush(COLOR_BTNFACE);
        case WM_DRAWITEM: {
            DRAWITEMSTRUCT* i = (DRAWITEMSTRUCT*)l;
            HBRUSH b = CreateSolidBrush(i->itemState & ODS_SELECTED ? RGB(150, 25, 25) : RGB(200, 40, 40));
            FillRect(i->hDC, &i->rcItem, b);
            DeleteObject(b);
            SetBkMode(i->hDC, TRANSPARENT);
            SetTextColor(i->hDC, RGB(255, 255, 255));
            SelectObject(i->hDC, big);
            DrawTextW(i->hDC, L"STOP   (Esc)", -1, &i->rcItem, DT_CENTER | DT_VCENTER | DT_SINGLELINE);
            return TRUE;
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
            if (jobRunning && !ask(L"A job is running. Stop it and close the program?")) return 0;
            DestroyWindow(h);
            return 0;
        case WM_DESTROY: PostQuitMessage(0); return 0;
    }
    return DefWindowProcW(h, m, w, l);
}

static HMENU buildMenu() {
    HMENU b = CreateMenu(), f = CreatePopupMenu(), s = CreatePopupMenu(), t = CreatePopupMenu(), h = CreatePopupMenu();
    AppendMenuW(f, MF_STRING, ID_OPEN, L"&Open drawing...\tCtrl+O");
    AppendMenuW(f, MF_STRING, ID_SAVETEXT, L"&Save job as text...");
    AppendMenuW(f, MF_SEPARATOR, 0, 0);
    AppendMenuW(f, MF_STRING, ID_EXIT, L"E&xit");
    AppendMenuW(s, MF_STRING, ID_STRIPSET, L"&Strip and cut settings...");
    AppendMenuW(s, MF_STRING, ID_SETTINGS, L"All &machine settings (experts)...");
    AppendMenuW(s, MF_STRING, ID_CALIBRATE, L"&Calibrate feed...");
    AppendMenuW(s, MF_STRING, ID_IMPORT, L"&Import from original program...");
    AppendMenuW(s, MF_SEPARATOR, 0, 0);
    AppendMenuW(s, MF_STRING, ID_NOTEPAD, L"Edit settings and bend table in &Notepad");
    AppendMenuW(s, MF_STRING, ID_RELOAD, L"&Reload settings file");
    AppendMenuW(t, MF_STRING, ID_TESTARC, L"Test arc, &left bend...");
    AppendMenuW(t, MF_STRING, ID_TESTARCR, L"Test arc, &right bend...");
    AppendMenuW(t, MF_STRING, ID_ARCRESULT, L"&Enter test arc result...");
    AppendMenuW(t, MF_SEPARATOR, 0, 0);
    AppendMenuW(t, MF_STRING, ID_SWING180, L"Turn cutter to the &back (180 deg)");
    AppendMenuW(t, MF_STRING, ID_SWING0, L"Turn cutter to the &front (0 deg)");
    AppendMenuW(t, MF_SEPARATOR, 0, 0);
    AppendMenuW(t, MF_STRING | MF_CHECKED, ID_BUTTONS, L"Use the feed buttons on the &machine");
    AppendMenuW(h, MF_STRING, ID_HELPTEXT, L"&How to use\tF1");
    AppendMenuW(h, MF_STRING, ID_ABOUT, L"&About");
    AppendMenuW(b, MF_POPUP, (UINT_PTR)f, L"&File");
    AppendMenuW(b, MF_POPUP, (UINT_PTR)s, L"&Settings");
    AppendMenuW(b, MF_POPUP, (UINT_PTR)t, L"&Test");
    AppendMenuW(b, MF_POPUP, (UINT_PTR)h, L"&Help");
    return b;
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

    logLine(0, "program start 1.3");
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

    LOGFONTW lf = {};
    lf.lfHeight = -12; lf.lfCharSet = DEFAULT_CHARSET;
    wcscpy(lf.lfFaceName, L"Tahoma");
    font = CreateFontIndirectW(&lf);
    lf.lfWeight = FW_BOLD;
    bold = CreateFontIndirectW(&lf);
    lf.lfHeight = -18;
    big = CreateFontIndirectW(&lf);

    WNDCLASSW c = {};
    c.lpfnWndProc = wndProc; c.hInstance = inst; c.lpszClassName = L"DbxMain";
    c.hCursor = LoadCursor(0, IDC_ARROW); c.hIcon = LoadIcon(0, IDI_APPLICATION);
    RegisterClassW(&c);
    c.lpfnWndProc = viewProc; c.lpszClassName = L"DbxView"; c.hCursor = LoadCursor(0, IDC_CROSS); c.style = CS_HREDRAW | CS_VREDRAW;
    RegisterClassW(&c);
    RECT work;
    SystemParametersInfoW(SPI_GETWORKAREA, 0, &work, 0);
    wnd = CreateWindowW(L"DbxMain", TITLE, WS_OVERLAPPEDWINDOW | WS_CLIPCHILDREN, work.left, work.top,
                        std::min(1180L, work.right - work.left), std::min(760L, work.bottom - work.top), 0, buildMenu(), inst, 0);
    buildPanel();
    view = CreateWindowW(L"DbxView", L"", WS_CHILD | WS_VISIBLE, 0, 0, 10, 10, wnd, 0, inst, 0);
    layout();
    DragAcceptFiles(wnd, TRUE);
    // Running as administrator, Windows 7 blocks files dropped from the desktop unless allowed.
    typedef BOOL(WINAPI * Filter)(UINT, DWORD);
    Filter allow = (Filter)(void*)GetProcAddress(GetModuleHandleW(L"user32.dll"), "ChangeWindowMessageFilter");
    if (allow) { allow(WM_DROPFILES, 1); allow(WM_COPYDATA, 1); allow(0x0049, 1); }
    ShowWindow(wnd, show);
    ctl->enableButtons(true);
    ctl->start();
    SetTimer(wnd, 1, 80, 0);

    int argc = 0;
    LPWSTR* argv = CommandLineToArgvW(GetCommandLineW(), &argc);
    if (!startNote.empty()) info(startNote);
    if (simulated && rep.needSetup && !rep.setup.empty() &&
        ask(L"Start the ADTECH driver setup now?\n\n" + rep.setup + L"\n\nThis program closes. Click through the setup, restart the PC, then start this program again.")) {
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
