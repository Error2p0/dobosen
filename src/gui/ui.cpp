#include "ui.h"
#include <algorithm>
#include <commctrl.h>
#include <objidl.h>
#include <gdiplus.h>

namespace ui {
using namespace Gdiplus;

HFONT body, strong, small_, title, large;
void (*onEscape)() = 0;
static HINSTANCE inst;
static HICON appIcon;
static WNDPROC baseButton, baseEdit;

static Color col(COLORREF c, int a = 255) { return Color((BYTE)a, GetRValue(c), GetGValue(c), GetBValue(c)); }
static COLORREF mix(COLORREF a, COLORREF b, double t) {
    return RGB((int)(GetRValue(a) + (GetRValue(b) - GetRValue(a)) * t), (int)(GetGValue(a) + (GetGValue(b) - GetGValue(a)) * t),
               (int)(GetBValue(a) + (GetBValue(b) - GetBValue(a)) * t));
}

static int CALLBACK found(const LOGFONTW*, const TEXTMETRICW*, DWORD, LPARAM p) { *(bool*)p = true; return 0; }
static bool hasFont(const wchar_t* n) {
    HDC d = GetDC(0);
    bool f = false;
    LOGFONTW l = {};
    l.lfCharSet = DEFAULT_CHARSET;
    lstrcpynW(l.lfFaceName, n, LF_FACESIZE);
    EnumFontFamiliesExW(d, &l, (FONTENUMPROCW)found, (LPARAM)&f, 0);
    ReleaseDC(0, d);
    return f;
}
static HFONT font(int px, bool heavy) {
    static const bool segoe = hasFont(L"Segoe UI"), semi = hasFont(L"Segoe UI Semibold");
    LOGFONTW l = {};
    l.lfHeight = -px;
    l.lfCharSet = DEFAULT_CHARSET;
    l.lfQuality = CLEARTYPE_QUALITY;
    l.lfWeight = heavy ? (segoe && semi ? FW_SEMIBOLD : FW_BOLD) : FW_NORMAL;
    lstrcpynW(l.lfFaceName, segoe ? (heavy && semi ? L"Segoe UI Semibold" : L"Segoe UI") : L"Tahoma", LF_FACESIZE);
    return CreateFontIndirectW(&l);
}

// ------------------------------------------------------------------ painting

static void path(GraphicsPath& p, const RECT& r, int rad) {
    float x = r.left + .5f, y = r.top + .5f, w = r.right - r.left - 1.f, h = r.bottom - r.top - 1.f, d = (float)std::min<LONG>(rad * 2, r.bottom - r.top - 1);
    if (d < 1) { p.AddRectangle(RectF(x, y, w, h)); return; }
    p.AddArc(x, y, d, d, 180, 90);
    p.AddArc(x + w - d, y, d, d, 270, 90);
    p.AddArc(x + w - d, y + h - d, d, d, 0, 90);
    p.AddArc(x, y + h - d, d, d, 90, 90);
    p.CloseFigure();
}
void round(HDC d, const RECT& r, int rad, COLORREF fill, COLORREF border) {
    if (r.right - r.left < 2 || r.bottom - r.top < 2) return;
    Graphics g(d);
    g.SetSmoothingMode(SmoothingModeAntiAlias);
    GraphicsPath p;
    path(p, r, rad);
    SolidBrush b(col(fill));
    g.FillPath(&b, &p);
    Pen n(col(border));
    g.DrawPath(&n, &p);
}
void circle(HDC d, double x, double y, double rad, COLORREF c) {
    Graphics g(d);
    g.SetSmoothingMode(SmoothingModeAntiAlias);
    SolidBrush b(col(c));
    g.FillEllipse(&b, (REAL)(x - rad), (REAL)(y - rad), (REAL)(2 * rad), (REAL)(2 * rad));
}
void text(HDC d, const W& s, const RECT& r, HFONT f, COLORREF c, UINT format) {
    HGDIOBJ o = SelectObject(d, f);
    SetBkMode(d, TRANSPARENT);
    SetTextColor(d, c);
    SetTextAlign(d, TA_LEFT);
    RECT q = r;
    DrawTextW(d, s.c_str(), -1, &q, format | DT_NOPREFIX);
    SelectObject(d, o);
}
int width(HDC d, const W& s, HFONT f) {
    HGDIOBJ o = SelectObject(d, f);
    SIZE z = {0, 0};
    GetTextExtentPoint32W(d, s.c_str(), (int)s.size(), &z);
    SelectObject(d, o);
    return z.cx;
}

// ------------------------------------------------------------------- buttons

struct Btn {
    Style style; COLORREF under; HFONT font; bool hover, on; int sel;
    std::vector<W> items;
    void (*down)(int); void (*up)();
};
static Btn* of(HWND h) { return (Btn*)GetWindowLongPtrW(h, GWLP_USERDATA); }
static bool isPick(Style s) { return s == PICK || s == HEADER_PICK; }

static LRESULT CALLBACK buttonProc(HWND h, UINT m, WPARAM w, LPARAM l) {
    Btn* b = of(h);
    if (!b) return CallWindowProcW(baseButton, h, m, w, l);
    const int id = GetDlgCtrlID(h);
    switch (m) {
        case WM_ERASEBKGND: return 1;
        case WM_MOUSEMOVE:
            if (!b->hover) {
                TRACKMOUSEEVENT t = {sizeof t, TME_LEAVE, h, 0};
                TrackMouseEvent(&t);
                b->hover = true;
                InvalidateRect(h, 0, FALSE);
            }
            break;
        case WM_MOUSELEAVE: b->hover = false; InvalidateRect(h, 0, FALSE); break;
        case WM_LBUTTONDBLCLK: m = WM_LBUTTONDOWN;   // a quick second press counts like the first
        // fall through
        case WM_LBUTTONDOWN:
            if (b->down) b->down(id);
            if (b->style == DANGER) SendMessageW(GetParent(h), WM_COMMAND, MAKEWPARAM(id, BN_CLICKED), (LPARAM)h);
            break;
        case WM_LBUTTONUP: case WM_CAPTURECHANGED: case WM_KILLFOCUS: if (b->up) b->up(); break;
        case WM_GETDLGCODE:
            if (l && ((MSG*)l)->wParam == VK_RETURN) return DLGC_BUTTON | DLGC_WANTMESSAGE;
            break;
        case WM_KEYDOWN: case WM_KEYUP:
            if (b->down && (w == VK_SPACE || w == VK_RETURN)) return 0;   // hold buttons only by mouse
            if (w == VK_RETURN) {
                if (m == WM_KEYDOWN) SendMessageW(h, BM_CLICK, 0, 0);
                return 0;
            }
            break;
        case WM_NCDESTROY:
            SetWindowLongPtrW(h, GWLP_USERDATA, 0);
            delete b;
            break;
    }
    return CallWindowProcW(baseButton, h, m, w, l);
}

HWND button(HWND parent, const W& t, int id, int x, int y, int w, int h, Style s, COLORREF under, HFONT f) {
    HWND b = CreateWindowExW(0, L"BUTTON", t.c_str(), WS_CHILD | WS_VISIBLE | WS_TABSTOP | BS_OWNERDRAW, x, y, w, h, parent, (HMENU)(INT_PTR)id, inst, 0);
    Btn* n = new Btn;
    n->style = s; n->under = under; n->font = f ? f : body; n->hover = n->on = false; n->sel = 0; n->down = 0; n->up = 0;
    SetWindowLongPtrW(b, GWLP_USERDATA, (LONG_PTR)n);
    baseButton = (WNDPROC)SetWindowLongPtrW(b, GWLP_WNDPROC, (LONG_PTR)buttonProc);
    return b;
}
void restyle(HWND h, Style s, const W& t) {
    Btn* b = of(h);
    wchar_t old[128];
    GetWindowTextW(h, old, 128);
    if (!b || (b->style == s && t == old)) return;
    b->style = s;
    SetWindowTextW(h, t.c_str());
    InvalidateRect(h, 0, FALSE);
}
void setHold(HWND h, void (*down)(int), void (*up)()) { if (Btn* b = of(h)) { b->down = down; b->up = up; } }
void options(HWND h, const std::vector<W>& items, int sel) { if (Btn* b = of(h)) { b->items = items; select(h, sel); } }
int selected(HWND h) { Btn* b = of(h); return b ? b->sel : 0; }
void select(HWND h, int i) {
    Btn* b = of(h);
    if (!b) return;
    b->sel = i;
    if (i >= 0 && i < (int)b->items.size()) SetWindowTextW(h, b->items[i].c_str());
    InvalidateRect(h, 0, FALSE);
}
bool isOn(HWND h) { Btn* b = of(h); return b && b->on; }
void setOn(HWND h, bool on) { if (Btn* b = of(h)) { b->on = on; InvalidateRect(h, 0, FALSE); } }

static void drawButton(const DRAWITEMSTRUCT* i) {
    Btn* b = of(i->hwndItem);
    if (!b) return;
    const int w = i->rcItem.right, h = i->rcItem.bottom;
    HDC d = CreateCompatibleDC(i->hDC);
    HBITMAP bm = CreateCompatibleBitmap(i->hDC, w, h);
    HGDIOBJ obm = SelectObject(d, bm);
    HBRUSH bg = CreateSolidBrush(b->under);
    RECT r = {0, 0, w, h};
    FillRect(d, &r, bg);
    DeleteObject(bg);
    const bool off = (i->itemState & ODS_DISABLED) != 0, down = (i->itemState & ODS_SELECTED) != 0, focus = (i->itemState & ODS_FOCUS) != 0;
    wchar_t t[160];
    GetWindowTextW(i->hwndItem, t, 160);
    if (b->style == SWITCH) {
        RECT tr = {1, h / 2 - 10, 37, h / 2 + 10};
        COLORREF c = b->on ? GREEN : RGB(176, 187, 184);
        round(d, tr, 10, c, focus ? INK : c);
        circle(d, b->on ? 27 : 11, h / 2 - .0, 7, RGB(255, 255, 255));
        RECT q = {46, 0, w, h};
        text(d, t, q, b->font, INK);
    } else {
        COLORREF fill = CARD, line = LINE, ink = INK;
        switch (b->style) {
            case PRIMARY: fill = line = GREEN; ink = RGB(255, 255, 255); break;
            case DANGER: fill = line = RED; ink = RGB(255, 255, 255); break;
            case ACTIVE: fill = AMBER_SOFT; line = AMBER; ink = AMBER; break;
            case HEADER: case HEADER_PICK: fill = line = HEAD2; ink = RGB(255, 255, 255); break;
            case HEADER_PRIMARY: fill = line = GREEN; ink = RGB(255, 255, 255); break;
            default: break;
        }
        const bool dark = b->style != NORMAL && b->style != PICK && b->style != ACTIVE;
        if (off) {
            fill = b->under == HEAD ? RGB(34, 49, 55) : RGB(240, 243, 241);
            line = fill;
            ink = b->under == HEAD ? RGB(110, 126, 131) : RGB(165, 176, 173);
        } else if (down) fill = mix(fill, RGB(0, 0, 0), dark ? .18 : .10);
        else if (b->hover) { fill = mix(fill, dark ? RGB(255, 255, 255) : INK, dark ? .12 : .05); if (!dark) line = mix(line, INK, .25); }
        if (focus && !off) line = dark ? RGB(255, 255, 255) : GREEN;
        round(d, r, 6, fill, line);
        RECT q = {10, 0, w - 10, h};
        if (isPick(b->style)) {
            q.right = w - 28;
            text(d, t, q, b->font, ink, DT_LEFT | DT_VCENTER | DT_SINGLELINE | DT_END_ELLIPSIS);
            Graphics g(d);
            g.SetSmoothingMode(SmoothingModeAntiAlias);
            Pen n(col(ink), 1.6f);
            REAL cx = w - 17.f, cy = h / 2.f;
            g.DrawLine(&n, cx - 4, cy - 2, cx, cy + 2);
            g.DrawLine(&n, cx, cy + 2, cx + 4, cy - 2);
        } else { q.left = 4; q.right = w - 4; text(d, t, q, b->font, ink, DT_CENTER | DT_VCENTER | DT_SINGLELINE | DT_END_ELLIPSIS); }
    }
    BitBlt(i->hDC, 0, 0, w, h, d, 0, 0, SRCCOPY);
    SelectObject(d, obm);
    DeleteObject(bm);
    DeleteDC(d);
}

static void openList(HWND h) {
    Btn* b = of(h);
    HMENU m = CreatePopupMenu();
    for (size_t i = 0; i < b->items.size(); i++) AppendMenuW(m, MF_STRING | ((int)i == b->sel ? MF_CHECKED : 0), i + 1, b->items[i].c_str());
    RECT r;
    GetWindowRect(h, &r);
    int c = TrackPopupMenu(m, TPM_RETURNCMD | TPM_LEFTALIGN | TPM_TOPALIGN, r.left, r.bottom + 2, 0, GetParent(h), 0);
    DestroyMenu(m);
    if (c > 0 && IsWindow(h)) {
        select(h, c - 1);
        SendMessageW(GetParent(h), WM_COMMAND, MAKEWPARAM(GetDlgCtrlID(h), CBN_SELCHANGE), (LPARAM)h);
    }
}

// -------------------------------------------------------------------- fields

static void frameOf(HWND e, RECT& r) {
    GetWindowRect(e, &r);
    MapWindowPoints(0, GetParent(e), (POINT*)&r, 2);
    int pad = (int)GetWindowLongPtrW(e, GWLP_USERDATA);
    r.left -= 9; r.right += 9; r.top -= pad; r.bottom += pad;
}
static LRESULT CALLBACK editProc(HWND h, UINT m, WPARAM w, LPARAM l) {
    if (m == WM_SETFOCUS || m == WM_KILLFOCUS || m == WM_ENABLE) {
        RECT r;
        frameOf(h, r);
        InvalidateRect(GetParent(h), &r, FALSE);
    }
    LRESULT z = CallWindowProcW(baseEdit, h, m, w, l);
    if (m == WM_SETFOCUS) PostMessageW(h, EM_SETSEL, 0, -1);
    return z;
}
void moveEdit(HWND e, int x, int y, int w, int h) {
    int pad = (h - 20) / 2;
    SetWindowLongPtrW(e, GWLP_USERDATA, pad);
    MoveWindow(e, x + 9, y + pad, w - 18, h - 2 * pad, TRUE);
}
HWND edit(HWND parent, const W& t, int id, int x, int y, int w, int h) {
    HWND e = CreateWindowExW(0, L"EDIT", t.c_str(), WS_CHILD | WS_VISIBLE | WS_TABSTOP | ES_AUTOHSCROLL, x, y, w, h, parent, (HMENU)(INT_PTR)id, inst, 0);
    SendMessageW(e, WM_SETFONT, (WPARAM)body, 0);
    moveEdit(e, x, y, w, h);
    baseEdit = (WNDPROC)SetWindowLongPtrW(e, GWLP_WNDPROC, (LONG_PTR)editProc);
    return e;
}
void paintFields(HWND h, HDC d) {
    for (HWND c = GetWindow(h, GW_CHILD); c; c = GetWindow(c, GW_HWNDNEXT)) {
        wchar_t n[16];
        GetClassNameW(c, n, 16);
        if (lstrcmpiW(n, L"Edit") || !IsWindowVisible(c)) continue;
        RECT r;
        frameOf(c, r);
        round(d, r, 6, IsWindowEnabled(c) ? CARD : RGB(240, 243, 241), GetFocus() == c ? GREEN : LINE);
    }
}
HWND label(HWND parent, const W& t, int x, int y, int w, int h, HFONT f, COLORREF c) {
    HWND s = CreateWindowExW(0, L"STATIC", t.c_str(), WS_CHILD | WS_VISIBLE | SS_NOPREFIX, x, y, w, h, parent, 0, inst, 0);
    SendMessageW(s, WM_SETFONT, (WPARAM)(f ? f : body), 0);
    SetWindowLongPtrW(s, GWLP_USERDATA, (LONG_PTR)c);
    return s;
}

bool handle(HWND h, UINT m, WPARAM w, LPARAM l, LRESULT* z) {
    static HBRUSH white = CreateSolidBrush(CARD), grey = CreateSolidBrush(RGB(240, 243, 241));
    if (m == WM_DRAWITEM && ((DRAWITEMSTRUCT*)l)->CtlType == ODT_BUTTON) { drawButton((DRAWITEMSTRUCT*)l); *z = TRUE; return true; }
    if (m == WM_CTLCOLORSTATIC) {
        wchar_t n[16];
        GetClassNameW((HWND)l, n, 16);
        SetBkMode((HDC)w, TRANSPARENT);
        if (!lstrcmpiW(n, L"Edit")) { SetTextColor((HDC)w, MUTED); *z = (LRESULT)grey; return true; }   // disabled field
        SetTextColor((HDC)w, (COLORREF)GetWindowLongPtrW((HWND)l, GWLP_USERDATA));
        *z = (LRESULT)white;
        return true;
    }
    if (m == WM_CTLCOLOREDIT) { SetTextColor((HDC)w, INK); SetBkColor((HDC)w, CARD); *z = (LRESULT)white; return true; }
    if (m == WM_COMMAND && l && HIWORD(w) == BN_CLICKED) {
        wchar_t n[16];
        GetClassNameW((HWND)l, n, 16);
        Btn* b = lstrcmpiW(n, L"Button") ? 0 : of((HWND)l);
        if (b && isPick(b->style)) { openList((HWND)l); *z = 0; return true; }
        if (b && b->style == SWITCH) setOn((HWND)l, !b->on);
    }
    (void)h;
    return false;
}

// ------------------------------------------------------------------- dialogs

struct Dlg { bool (*command)(int, int); void (*paint)(HDC, const RECT&); bool finished; Dlg* outer; };
static Dlg* active;
void done() { if (active) active->finished = true; }

static LRESULT CALLBACK dialogProc(HWND h, UINT m, WPARAM w, LPARAM l) {
    LRESULT z;
    if (handle(h, m, w, l, &z)) return z;
    Dlg* g = (Dlg*)GetWindowLongPtrW(h, GWLP_USERDATA);
    switch (m) {
        case WM_ERASEBKGND: return 1;
        case WM_PAINT: {
            PAINTSTRUCT ps;
            HDC d = BeginPaint(h, &ps), k = CreateCompatibleDC(d);
            RECT r;
            GetClientRect(h, &r);
            HBITMAP b = CreateCompatibleBitmap(d, r.right, r.bottom);
            HGDIOBJ o = SelectObject(k, b);
            HBRUSH c = CreateSolidBrush(CARD);
            FillRect(k, &r, c);
            DeleteObject(c);
            if (g && g->paint) g->paint(k, r);
            paintFields(h, k);
            BitBlt(d, 0, 0, r.right, r.bottom, k, 0, 0, SRCCOPY);
            SelectObject(k, o);
            DeleteObject(b);
            DeleteDC(k);
            EndPaint(h, &ps);
            return 0;
        }
        case WM_NOTIFY: case WM_COMMAND: {
            if (!g) break;
            int id = m == WM_NOTIFY ? (int)((NMHDR*)l)->idFrom : LOWORD(w), code = m == WM_NOTIFY ? (int)((NMHDR*)l)->code : HIWORD(w);
            if (g->command && g->command(id, code)) return 0;
            if (m == WM_COMMAND && id == IDCANCEL && code == 0) g->finished = true;
            break;
        }
        case WM_CLOSE: if (g) g->finished = true; return 0;
    }
    return DefWindowProcW(h, m, w, l);
}
HWND dialog(HWND owner, const W& t, int w, int h, bool (*command)(int, int), void (*paint)(HDC, const RECT&)) {
    RECT f = {0, 0, w, h}, o, a;
    const DWORD st = WS_POPUP | WS_CAPTION | WS_SYSMENU | WS_CLIPCHILDREN;
    AdjustWindowRectEx(&f, st, FALSE, 0);
    GetWindowRect(owner, &o);
    SystemParametersInfoW(SPI_GETWORKAREA, 0, &a, 0);
    int fw = f.right - f.left, fh = f.bottom - f.top;
    int x = std::max<int>(a.left, std::min<int>((o.left + o.right - fw) / 2, a.right - fw)), y = std::max<int>(a.top, std::min<int>((o.top + o.bottom - fh) / 2, a.bottom - fh));
    HWND d = CreateWindowExW(0, L"DbxDialog", t.c_str(), st, x, y, fw, fh, owner, 0, inst, 0);
    Dlg* g = new Dlg;
    g->command = command; g->paint = paint; g->finished = false; g->outer = active;
    active = g;
    SetWindowLongPtrW(d, GWLP_USERDATA, (LONG_PTR)g);
    return d;
}
void run(HWND d) {
    Dlg* g = active;
    HWND owner = GetWindow(d, GW_OWNER);
    EnableWindow(owner, FALSE);
    ShowWindow(d, SW_SHOW);
    if (!GetFocus() || !IsChild(d, GetFocus())) SetFocus(GetNextDlgTabItem(d, 0, FALSE));
    MSG m;
    while (!g->finished) {
        int k = GetMessageW(&m, 0, 0, 0);
        if (k <= 0) { PostQuitMessage((int)m.wParam); break; }
        if (m.message == WM_KEYDOWN && m.wParam == VK_ESCAPE) {
            if (onEscape) onEscape();
            SendMessageW(d, WM_COMMAND, IDCANCEL, 0);
            continue;
        }
        if (!IsDialogMessageW(d, &m)) { TranslateMessage(&m); DispatchMessageW(&m); }
    }
    EnableWindow(owner, TRUE);
    active = g->outer;
    SetWindowLongPtrW(d, GWLP_USERDATA, 0);
    DestroyWindow(d);
    delete g;
    SetForegroundWindow(owner);
}

static bool answer;
static Kind shownKind;
static W shownText;
static bool messageCommand(int id, int code) {
    if (code || (id != IDOK && id != IDCANCEL)) return false;
    answer = id == IDOK;
    done();
    return true;
}
static void footer(HDC d, const RECT& r) {
    RECT f = {0, r.bottom - 62, r.right, r.bottom};
    HBRUSH b = CreateSolidBrush(PAGE);
    FillRect(d, &f, b);
    DeleteObject(b);
}
static void messagePaint(HDC d, const RECT& r) {
    footer(d, r);
    COLORREF c = shownKind == PROBLEM ? RED : shownKind == WARNING ? AMBER : GREEN;
    circle(d, 40, 42, 17, c);
    RECT i = {23, 25, 57, 59};
    text(d, shownKind == QUESTION ? L"?" : shownKind == INFO ? L"i" : L"!", i, title, RGB(255, 255, 255), DT_CENTER | DT_VCENTER | DT_SINGLELINE);
    RECT q = {76, 28, r.right - 24, r.bottom - 62};
    text(d, shownText, q, body, INK, DT_LEFT | DT_WORDBREAK | DT_EDITCONTROL);
}
bool message(HWND owner, const W& s, Kind k, const W& yes, const W& no) {
    const Kind oldKind = shownKind;
    const W oldText = shownText;
    shownKind = k;
    shownText = s;
    HDC c = GetDC(0);
    HGDIOBJ o = SelectObject(c, body);
    RECT q = {0, 0, 380, 0};
    DrawTextW(c, s.c_str(), -1, &q, DT_CALCRECT | DT_WORDBREAK | DT_NOPREFIX);
    if (q.bottom > 260) { q.right = 600; q.bottom = 0; DrawTextW(c, s.c_str(), -1, &q, DT_CALCRECT | DT_WORDBREAK | DT_NOPREFIX | DT_EDITCONTROL); }
    else q.right = 380;
    int by = std::max(108, width(c, yes, strong) + 36);
    SelectObject(c, o);
    ReleaseDC(0, c);
    int w = q.right + 104, h = std::max<int>(q.bottom, 34) + 28 + 26 + 62;
    HWND d = dialog(owner, L"Dobosen Control", w, h, messageCommand, messagePaint);
    int x = w - 20 - (no.empty() ? by : 108);
    if (!no.empty()) { button(d, no, IDCANCEL, x, h - 48, 108, 34, NORMAL, PAGE); x -= by + 10; }
    HWND ok = button(d, yes, IDOK, x, h - 48, by, 34, PRIMARY, PAGE, strong);
    SetFocus(ok);
    answer = false;
    run(d);
    shownKind = oldKind;
    shownText = oldText;
    return answer;
}

static HWND promptField;
static W promptValue;
static bool promptCommand(int id, int code) {
    if (code || (id != IDOK && id != IDCANCEL)) return false;
    answer = id == IDOK;
    wchar_t b[256];
    GetWindowTextW(promptField, b, 256);
    promptValue = b;
    done();
    return true;
}
bool prompt(HWND owner, const W& t, const W& s, W& value) {
    HDC c = GetDC(0);
    HGDIOBJ o = SelectObject(c, body);
    RECT q = {0, 0, 400, 0};
    DrawTextW(c, s.c_str(), -1, &q, DT_CALCRECT | DT_WORDBREAK | DT_NOPREFIX);
    SelectObject(c, o);
    ReleaseDC(0, c);
    int h = q.bottom + 22 + 14 + 34 + 24 + 62;
    HWND d = dialog(owner, t, 448, h, promptCommand, footer);
    label(d, s, 24, 22, 400, q.bottom + 2);
    promptField = edit(d, value, 10, 24, q.bottom + 36, 400, 34);
    button(d, L"OK", IDOK, 206, h - 48, 104, 34, PRIMARY, PAGE, strong);
    button(d, L"Cancel", IDCANCEL, 320, h - 48, 104, 34, NORMAL, PAGE);
    SetFocus(promptField);
    answer = false;
    run(d);
    if (answer) value = promptValue;
    return answer;
}

void init(HINSTANCE i, HICON icon) {
    inst = i;
    appIcon = icon;
    static ULONG_PTR token;
    GdiplusStartupInput in;
    GdiplusStartup(&token, &in, 0);
    body = font(14, false);
    strong = font(14, true);
    small_ = font(12, false);
    title = font(18, true);
    large = font(20, true);
    WNDCLASSW c = {};
    c.lpfnWndProc = dialogProc; c.hInstance = inst; c.lpszClassName = L"DbxDialog";
    c.hCursor = LoadCursor(0, IDC_ARROW); c.hIcon = icon;
    RegisterClassW(&c);
}
}  // namespace ui
