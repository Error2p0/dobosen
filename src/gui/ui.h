// Look and feel: colours, fonts, flat buttons, input fields and dialogs. No machine logic here.
#pragma once
#include <windows.h>
#include <string>
#include <vector>

namespace ui {
typedef std::wstring W;

const COLORREF INK = RGB(27, 40, 44), MUTED = RGB(104, 120, 124), LINE = RGB(214, 221, 218), PAGE = RGB(238, 242, 240),
               CARD = RGB(255, 255, 255), HEAD = RGB(24, 38, 43), HEAD2 = RGB(45, 63, 69), GREEN = RGB(27, 143, 80),
               GREEN_SOFT = RGB(226, 243, 233), RED = RGB(200, 48, 42), AMBER = RGB(196, 112, 8), AMBER_SOFT = RGB(255, 242, 220),
               BLUE = RGB(31, 105, 181);

extern HFONT body, strong, small_, title, large;
void init(HINSTANCE inst, HICON icon);

// PRIMARY green, DANGER red (acts when pressed, not when released), NORMAL outlined, ACTIVE switched on,
// HEADER for the dark bar, PICK opens a list, SWITCH is an on/off option with its text beside it.
enum Style { PRIMARY, DANGER, NORMAL, ACTIVE, HEADER, HEADER_PRIMARY, PICK, HEADER_PICK, SWITCH };
HWND button(HWND parent, const W& text, int id, int x, int y, int w, int h, Style s = NORMAL, COLORREF under = CARD, HFONT f = 0);
void restyle(HWND button, Style s, const W& text);
void setHold(HWND button, void (*down)(int id), void (*up)());   // acts while held

void options(HWND pick, const std::vector<W>& items, int selected);   // the parent gets CBN_SELCHANGE
int selected(HWND pick);
void select(HWND pick, int i);
bool isOn(HWND sw);
void setOn(HWND sw, bool on);

HWND edit(HWND parent, const W& text, int id, int x, int y, int w, int h);
void moveEdit(HWND e, int x, int y, int w, int h);
HWND label(HWND parent, const W& text, int x, int y, int w, int h, HFONT f = 0, COLORREF c = INK);

// Call from every window procedure that owns such controls. True: *result is the answer.
bool handle(HWND h, UINT m, WPARAM w, LPARAM l, LRESULT* result);
void paintFields(HWND h, HDC d);                              // frames of the input fields

void round(HDC d, const RECT& r, int radius, COLORREF fill, COLORREF border);
void circle(HDC d, double x, double y, double radius, COLORREF c);
void text(HDC d, const W& s, const RECT& r, HFONT f, COLORREF c, UINT format = DT_LEFT | DT_VCENTER | DT_SINGLELINE);
int width(HDC d, const W& s, HFONT f);

// Dialog windows: create, fill, run until done() is called.
HWND dialog(HWND owner, const W& title, int w, int h, bool (*command)(int id, int code) = 0, void (*paint)(HDC d, const RECT& r) = 0);
extern void (*onEscape)();      // called for every Esc in a dialog: it also stops the machine
void run(HWND dlg);
void done();

enum Kind { INFO, WARNING, PROBLEM, QUESTION };
bool message(HWND owner, const W& text, Kind k, const W& yes = L"OK", const W& no = L"");
bool prompt(HWND owner, const W& title, const W& text, W& value);
}  // namespace ui
