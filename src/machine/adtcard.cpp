#include "card.h"
#include <windows.h>
#include <shellapi.h>
#include <shlobj.h>
#include <algorithm>
#include <csetjmp>
#include <cstdio>
#include <cstring>
#include <vector>

namespace {
typedef int(__stdcall* F0)();
typedef int(__stdcall* F1)(int);
typedef int(__stdcall* F1P)(int, int*);
typedef int(__stdcall* F2)(int, int);
typedef int(__stdcall* F3)(int, int, int);
typedef int(__stdcall* F3L)(int, int, long);
typedef int(__stdcall* F3P)(int, int, int*);
typedef int(__stdcall* F3LP)(int, int, long*);
typedef int(__stdcall* F4)(int, int, int, int);
typedef int(__stdcall* F5)(int, int, int, int, int);
typedef int(__stdcall* FF)(int, int, int, long, long, long);
typedef float(__stdcall* FVer)(int);
typedef int(__stdcall* FIdx)(int*);

struct AdtCard : Card {
    HMODULE dll;
    int c;
    F5 limit; F4 stop0; F3P status; F1P inp; F3P stopdata; F3L acc, startv, speed, scmd, sact;
    F3LP gcmd, gact; F3L move; F2 dec, sudden, rbit, gout; F3 wbit; FF fifo; F1 rfifo, full, empty;

    AdtCard() : dll(0), c(0) {}
    ~AdtCard() { if (dll) FreeLibrary(dll); }

    int set_limit_mode(int a, int p, int n, int l) { return limit(c, a, p, n, l); }
    int set_stop0_mode(int a, int v, int l) { return stop0(c, a, v, l); }
    int get_status(int a, int* v) { return status(c, a, v); }
    int get_inp_status(int* v) { return inp(c, v); }
    int get_stopdata(int a, int* v) { return stopdata(c, a, v); }
    int set_acc(int a, long v) { return acc(c, a, v); }
    int set_startv(int a, long v) { return startv(c, a, v); }
    int set_speed(int a, long v) { return speed(c, a, v); }
    int set_command_pos(int a, long v) { return scmd(c, a, v); }
    int set_actual_pos(int a, long v) { return sact(c, a, v); }
    int get_command_pos(int a, long* v) { return gcmd(c, a, v); }
    int get_actual_pos(int a, long* v) { return gact(c, a, v); }
    int pmove(int a, long v) { return move(c, a, v); }
    int dec_stop(int a) { return dec(c, a); }
    int sudden_stop(int a) { return sudden(c, a); }
    int read_bit(int n) { return rbit(c, n); }
    int get_out(int n) { return gout(c, n); }
    int write_bit(int n, int v) { return wbit(c, n, v); }
    int fifo_inp_move2(int a, int b, long p, long q, long s) { return fifo(c, a, b, p, q, s); }
    int reset_fifo() { return rfifo(c); }
    int read_fifo_full() { return full(c); }
    int read_fifo_empty() { return empty(c); }
};

template <class T> bool load(HMODULE h, const char* n, T& f, std::string& err) {
    f = (T)(void*)GetProcAddress(h, n);
    if (!f && err.empty()) err = std::string("8940A1.dll has no function ") + n;
    return f != 0;
}

// ----------------------------------------------------------------- crash guard
// A DLL that does not fit this Windows version is killed by Windows at its first access to
// the card (privileged instruction). Catch that during initialisation and carry on.
jmp_buf escape;
volatile DWORD guarded = 0, guardCode = 0;
void leave() { longjmp(escape, 1); }
LONG CALLBACK onException(EXCEPTION_POINTERS* e) {
    DWORD c = e->ExceptionRecord->ExceptionCode;
    if (guarded != GetCurrentThreadId() ||
        (c != EXCEPTION_PRIV_INSTRUCTION && c != EXCEPTION_ACCESS_VIOLATION && c != EXCEPTION_ILLEGAL_INSTRUCTION))
        return EXCEPTION_CONTINUE_SEARCH;
    guarded = 0;
    guardCode = c;
    e->ContextRecord->Eip = (DWORD)(void*)leave;
    e->ContextRecord->Esp = ((e->ContextRecord->Esp - 64) & ~15u) - 4;
    return EXCEPTION_CONTINUE_EXECUTION;
}
// False when the call crashed.
bool guardedInit(F0 init, int* result) {
    PVOID h = AddVectoredExceptionHandler(1, onException);
    bool ok = false;
    if (setjmp(escape) == 0) {
        guarded = GetCurrentThreadId();
        *result = init();
        guarded = 0;
        ok = true;
    }
    RemoveVectoredExceptionHandler(h);
    return ok;
}
}  // namespace

static Card* openOne(const wchar_t* path, int cardNo, std::string& info, int& code) {
    char b[200];
    code = 1;   // positive: did not get as far as the card
    HMODULE h = LoadLibraryW(path);
    if (!h) {
        std::sprintf(b, "8940A1.dll could not be loaded (Windows error %lu).", GetLastError());
        info = b;
        return 0;
    }
    AdtCard* k = new AdtCard;
    k->dll = h;
    F0 init; F1 lib; FVer hw;
    std::string err;
    load(h, "adt8940a1_initial", init, err);
    load(h, "get_lib_version", lib, err);
    load(h, "get_hardware_ver", hw, err);
    load(h, "set_limit_mode", k->limit, err);
    load(h, "set_stop0_mode", k->stop0, err);
    load(h, "get_status", k->status, err);
    load(h, "get_inp_status", k->inp, err);
    load(h, "get_stopdata", k->stopdata, err);
    load(h, "set_acc", k->acc, err);
    load(h, "set_startv", k->startv, err);
    load(h, "set_speed", k->speed, err);
    load(h, "set_command_pos", k->scmd, err);
    load(h, "set_actual_pos", k->sact, err);
    load(h, "get_command_pos", k->gcmd, err);
    load(h, "get_actual_pos", k->gact, err);
    load(h, "pmove", k->move, err);
    load(h, "dec_stop", k->dec, err);
    load(h, "sudden_stop", k->sudden, err);
    load(h, "read_bit", k->rbit, err);
    load(h, "get_out", k->gout, err);
    load(h, "write_bit", k->wbit, err);
    load(h, "fifo_inp_move2", k->fifo, err);
    load(h, "reset_fifo", k->rfifo, err);
    load(h, "read_fifo_full", k->full, err);
    load(h, "read_fifo_empty", k->empty, err);
    if (!err.empty()) { info = err; delete k; return 0; }

    int n = 0;
    if (!guardedInit(init, &n)) {
        std::sprintf(b, "this 8940A1.dll does not work on this Windows version (exception %08lx)", (unsigned long)guardCode);
        info = b;
        k->dll = 0;      // left loaded: its state is unknown
        delete k;
        return 0;
    }
    if (n <= 0) {
        code = n;
        const char* why = n == 0 ? "no ADT-8940A1 card found"
                        : n == -1 ? "the card driver is not installed"
                        : n == -2 ? "PCI bridge fault"
                        : n == -3 ? "two cards have the same number"
                        : n == -4 ? "the card number switch cannot be read" : "unknown error";
        std::sprintf(b, "%s (code %d)", why, n);
        info = b;
        delete k;
        return 0;
    }
    k->c = cardNo;
    // Newer library versions number the cards by the rotary switch on the card.
    FIdx index = (FIdx)(void*)GetProcAddress(h, "get_card_index");
    int idx[10] = {0};
    if (index && cardNo == 0 && index(idx) == 0 && idx[0] >= 0 && idx[0] < 10) k->c = idx[0];
    std::sprintf(b, "ADT-8940A1 card %d, hardware V%.1f, library %d", k->c, (double)hw(k->c), lib(k->c));
    info = b;
    return k;
}

// ------------------------------------------------------ finding the right files
// ADTECH delivers three pairs of DLL and driver (adtcard.sys): for XP (device "giveio") and for
// Windows 7 with 32 and 64 bit (device "WinIo"). Only matching pairs work.

enum Kind { K_NONE, K_XP, K_WIN7, K_OTHER, K_64 };
struct Found { std::wstring path; Kind kind; int depth; unsigned long sum; };

static bool slurp(const std::wstring& n, std::string& out) {
    HANDLE f = CreateFileW(n.c_str(), GENERIC_READ, FILE_SHARE_READ | FILE_SHARE_WRITE, 0, OPEN_EXISTING, 0, 0);
    if (f == INVALID_HANDLE_VALUE) return false;
    DWORD size = GetFileSize(f, 0), got = 0;
    if (size > 5000000) size = 0;
    out.assign(size, 0);
    bool ok = size && ReadFile(f, &out[0], size, &got, 0) && got == size;
    CloseHandle(f);
    return ok;
}
static bool has(const std::string& d, const char* word) {   // as ASCII or UTF-16, any case
    std::string a, w;
    for (const char* p = word; *p; p++) { a += (char)tolower(*p); w += (char)tolower(*p); w += '\0'; }
    std::string l = d;
    for (size_t i = 0; i < l.size(); i++) if (l[i] >= 'A' && l[i] <= 'Z') l[i] += 32;
    return l.find(a) != std::string::npos || l.find(w) != std::string::npos;
}
static int machineOf(const std::string& d) {
    if (d.size() < 256 || d[0] != 'M' || d[1] != 'Z') return 0;
    unsigned o = *(const unsigned*)(d.data() + 60);
    return o + 6 < d.size() ? *(const unsigned short*)(d.data() + o + 4) : 0;
}
static Kind kindOf(const std::string& d) {
    int m = machineOf(d);
    if (!m) return K_NONE;
    if (m != 0x14c) return K_64;
    return has(d, "\\\\.\\giveio") ? K_XP : has(d, "\\\\.\\winio") ? K_WIN7 : K_OTHER;
}
static void search(const std::wstring& dir, int depth, std::vector<Found>& dlls, std::wstring& setup) {
    WIN32_FIND_DATAW f;
    HANDLE h = FindFirstFileW((dir + L"*").c_str(), &f);
    if (h == INVALID_HANDLE_VALUE) return;
    do {
        std::wstring n = f.cFileName;
        if (n == L"." || n == L"..") continue;
        if (f.dwFileAttributes & FILE_ATTRIBUTE_DIRECTORY) {
            if (depth < 4 && !(f.dwFileAttributes & FILE_ATTRIBUTE_REPARSE_POINT)) search(dir + n + L"\\", depth + 1, dlls, setup);
        } else if (!_wcsicmp(n.c_str(), L"8940A1.dll")) {
            std::string d;
            if (!slurp(dir + n, d)) continue;
            Found x = {dir + n, kindOf(d), depth, (unsigned long)d.size()};
            for (size_t i = 0; i < d.size(); i++) x.sum = x.sum * 31 + (unsigned char)d[i];
            bool dup = false;
            for (size_t i = 0; i < dlls.size(); i++) if (dlls[i].sum == x.sum) dup = true;
            if (!dup) dlls.push_back(x);
        } else if (!_wcsnicmp(n.c_str(), L"ADT8940A1_setup", 15) && n.size() > 4 && !_wcsicmp(n.c_str() + n.size() - 4, L".exe"))
            setup = dir + n;
    } while (FindNextFileW(h, &f));
    FindClose(h);
}
static std::string ascii(const std::wstring& w) {
    std::string s;
    for (size_t i = 0; i < w.size(); i++) s += w[i] < 128 ? (char)w[i] : '?';
    return s;
}
static bool wow64() {
    typedef BOOL(WINAPI * F)(HANDLE, PBOOL);
    F f = (F)(void*)GetProcAddress(GetModuleHandleW(L"kernel32.dll"), "IsWow64Process");
    BOOL w = FALSE;
    return f && f(GetCurrentProcess(), &w) && w;
}
static bool cardInWindows() {   // does Windows list the card's PCI number at all?
    HKEY k;
    bool seen = false;
    if (RegOpenKeyExW(HKEY_LOCAL_MACHINE, L"SYSTEM\\CurrentControlSet\\Enum\\PCI", 0, KEY_READ, &k)) return false;
    wchar_t n[256];
    for (DWORD i = 0; !seen; i++) {
        DWORD c = 256;
        if (RegEnumKeyExW(k, i, n, &c, 0, 0, 0, 0)) break;
        if (!_wcsnicmp(n, L"VEN_1022&DEV_8942", 17) || !_wcsnicmp(n, L"VEN_1022&DEV_8952", 17)) seen = true;
    }
    RegCloseKey(k);
    return seen;
}

Card* findAdtCard(const wchar_t* folder, int cardNo, CardReport& r) {
    OSVERSIONINFOW os = {};
    os.dwOSVersionInfoSize = sizeof os;
    GetVersionExW(&os);
    const bool xp = os.dwMajorVersion < 6, w64 = wow64();
    char b[300];
    std::sprintf(b, "Windows %lu.%lu %s, %s", os.dwMajorVersion, os.dwMinorVersion, w64 ? "64 bit" : "32 bit",
                 IsUserAnAdmin() ? "administrator" : "NOT administrator");
    r.lines.push_back(b);
    bool listed = cardInWindows();
    r.lines.push_back(listed ? "Card in Windows' device list: yes" : "Card in Windows' device list: no");

    // The driver file, as it is on disk (a 32 bit program sees 64 bit files under Sysnative).
    wchar_t win[MAX_PATH], sys[MAX_PATH];
    GetWindowsDirectoryW(win, MAX_PATH);
    GetSystemDirectoryW(sys, MAX_PATH);
    std::string d;
    std::wstring sf = std::wstring(win) + (w64 ? L"\\Sysnative\\adtcard.sys" : L"\\System32\\adtcard.sys");
    const char* drv = "missing";
    bool drvOk = false;
    if (slurp(sf, d)) {
        int m = machineOf(d);
        bool winio = has(d, "\\device\\winio"), give = has(d, "\\device\\giveio");
        drv = give ? "for Windows XP" : !winio ? "unknown" : m == 0x8664 ? "for Windows 7, 64 bit" : "for Windows 7, 32 bit";
        drvOk = xp ? give : winio && (m == 0x8664) == w64;
    }
    r.lines.push_back(std::string("Driver file adtcard.sys: ") + drv + (drvOk ? "" : "  <- does not fit"));

    std::vector<Found> dlls;
    search(folder, 0, dlls, r.setup);
    std::wstring unused;
    if (slurp(std::wstring(sys) + L"\\8940A1.dll", d)) {
        Found x = {std::wstring(sys) + L"\\8940A1.dll", kindOf(d), 9, 0};
        dlls.push_back(x);
    }
    const Kind want = xp ? K_XP : K_WIN7;
    std::string last;
    int code = 1;
    bool tried = false;
    for (int pass = 0; pass < 2; pass++)          // the fitting kind first, then unknown ones
        for (size_t i = 0; i < dlls.size(); i++) {
            if (dlls[i].kind != (pass ? K_OTHER : want)) continue;
            // Written before the attempt, so that the log names the file even if Windows kills us.
            if (r.log) r.log(r.ctx, "trying " + ascii(dlls[i].path));
            Card* c = openOne(dlls[i].path.c_str(), cardNo, last, code);
            if (c) { r.info = last; r.lines.push_back("Using " + ascii(dlls[i].path)); return c; }
            tried = true;
            r.lines.push_back(ascii(dlls[i].path) + ": " + last);
        }
    for (size_t i = 0; i < dlls.size(); i++)
        if (dlls[i].kind != want && dlls[i].kind != K_OTHER)
            r.lines.push_back("Not used: " + ascii(dlls[i].path) +
                              (dlls[i].kind == K_64 ? " (64 bit)" : dlls[i].kind == K_XP ? " (for Windows XP)" : " (for Windows 7)"));

    r.needSetup = false;
    if (!tried) {
        r.info = xp ? "No 8940A1.dll for Windows XP was found in the program folder."
                    : "No 8940A1.dll for Windows 7 was found. Copy the whole folder of the original program, "
                      "including the subfolder that contains \"Win7\".";
    } else if (!drvOk || code == -1) {   // without its driver the library may also answer "no card"
        r.info = std::string("The card driver for this Windows version is not installed (driver file: ") + drv +
                 "). Run the ADTECH setup as administrator, then restart the PC.";
        r.needSetup = true;
    } else if (code == 0) {
        r.info = listed ? "The driver file is in place and Windows sees the card, but the card does not answer. Restart the PC and try again."
                        : "The driver file is in place, but there is no ADT-8940A1 card. Switch the PC off and check that the card "
                          "sits firmly in its slot.";
    } else r.info = "The motion card could not be started: " + last + ".";
    return 0;
}
