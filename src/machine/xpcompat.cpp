// The compiler's runtime library calls GetTickCount64, which Windows XP does not have.
// Defining it here keeps the import out of the program.
#include <windows.h>

extern "C" {
static ULONGLONG WINAPI tick64() {
    static volatile LONG last = 0, wraps = 0;
    LONG now = (LONG)GetTickCount(), before = InterlockedExchange(&last, now);
    if ((DWORD)now < (DWORD)before && (DWORD)before - (DWORD)now > 0x80000000u) InterlockedIncrement(&wraps);
    return ((ULONGLONG)(DWORD)wraps << 32) | (DWORD)now;
}
extern ULONGLONG(WINAPI* impTick)() __asm__("__imp__GetTickCount64@0");
ULONGLONG(WINAPI* impTick)() = tick64;
}
