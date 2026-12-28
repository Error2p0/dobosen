// Small threading layer. Plain Win32 calls keep the program usable on Windows XP;
// the pthread branch exists for the automated tests.
#pragma once
#ifdef _WIN32
#include <windows.h>
struct Mutex {
    CRITICAL_SECTION c;
    Mutex() { InitializeCriticalSection(&c); }
    ~Mutex() { DeleteCriticalSection(&c); }
    void lock() { EnterCriticalSection(&c); }
    void unlock() { LeaveCriticalSection(&c); }
};
struct Thread {
    HANDLE h; void (*fn)(void*); void* arg;
    Thread() : h(0), fn(0), arg(0) {}
    static DWORD WINAPI run(LPVOID p) { Thread* t = (Thread*)p; t->fn(t->arg); return 0; }
    void start(void (*f)(void*), void* a) { fn = f; arg = a; h = CreateThread(0, 0, run, this, 0, 0); }
    void join() { if (h) { WaitForSingleObject(h, INFINITE); CloseHandle(h); h = 0; } }
};
#else
#include <pthread.h>
struct Mutex {
    pthread_mutex_t m;
    Mutex() { pthread_mutex_init(&m, 0); }
    ~Mutex() { pthread_mutex_destroy(&m); }
    void lock() { pthread_mutex_lock(&m); }
    void unlock() { pthread_mutex_unlock(&m); }
};
struct Thread {
    pthread_t h; bool on; void (*fn)(void*); void* arg;
    Thread() : on(false), fn(0), arg(0) {}
    static void* run(void* p) { Thread* t = (Thread*)p; t->fn(t->arg); return 0; }
    void start(void (*f)(void*), void* a) { fn = f; arg = a; on = pthread_create(&h, 0, run, this) == 0; }
    void join() { if (on) { pthread_join(h, 0); on = false; } }
};
#endif
struct Lock {
    Mutex& m;
    explicit Lock(Mutex& x) : m(x) { m.lock(); }
    ~Lock() { m.unlock(); }
};

struct Clock {
    virtual ~Clock() {}
    virtual double now() = 0;            // seconds
    virtual void sleepMs(double ms) = 0;
};
