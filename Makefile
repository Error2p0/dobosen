CORE = src/core/params.cpp src/core/geometry.cpp src/core/planner.cpp src/core/trajectory.cpp
MACH = src/machine/controller.cpp src/machine/simcard.cpp
HDRS = $(wildcard src/*/*.h)
WINCXX = i686-w64-mingw32-g++-posix
# 32 bit, static, Windows XP and later: 8940A1.dll is a 32 bit library.
WINFLAGS = -std=c++11 -O2 -Wall -Wextra -DUNICODE -D_UNICODE -D_WIN32_WINNT=0x0501 -DWINVER=0x0501 \
  -march=pentium4 -static -s -mwindows -Wl,--major-subsystem-version,5,--minor-subsystem-version,1 \
  -Wl,--major-os-version,5,--minor-os-version,1

all: dist/DobosenControl.exe

# Each group runs as a separate process: make -j8 test
GROUPS_ = settings original_job drawings inside_corners materials start_direction shorter_corners trajectory machine stop thread
test: $(GROUPS_:%=run_%)
run_%: build/test_all
	@./build/test_all $* > build/$*.log 2>&1; r=$$?; cat build/$*.log; exit $$r

TESTOBJ = $(patsubst %.cpp,build/%.o,tests/test_all.cpp $(CORE) $(MACH))
TESTFLAGS = -std=c++11 -g -O1 -Wall -Wextra -fsanitize=address,undefined -fno-sanitize-recover=undefined
build/%.o: %.cpp $(HDRS)
	@mkdir -p $(dir $@)
	g++ $(TESTFLAGS) -c $< -o $@
build/test_all: $(TESTOBJ)
	g++ $(TESTFLAGS) $(TESTOBJ) -lpthread -o $@

build/app.res: src/gui/app.rc src/gui/app.manifest src/gui/app.ico
	mkdir -p build
	i686-w64-mingw32-windres src/gui/app.rc -O coff -o $@

dist/DobosenControl.exe: src/gui/main.cpp src/gui/ui.cpp src/machine/adtcard.cpp src/machine/xpcompat.cpp $(CORE) $(MACH) $(HDRS) build/app.res
	mkdir -p dist
	$(WINCXX) $(WINFLAGS) src/gui/main.cpp src/gui/ui.cpp src/machine/adtcard.cpp src/machine/xpcompat.cpp $(CORE) $(MACH) build/app.res \
	  -lcomctl32 -lcomdlg32 -lgdi32 -luser32 -lshell32 -lwinmm -ladvapi32 -lgdiplus -o $@

.PHONY: all test

# Stand-in DLL to try the EXE's real-card code without hardware. Never install it on the machine.
build/fake/8940A1.dll: tests/fake_8940A1.cpp src/machine/simcard.cpp src/core/params.cpp $(HDRS)
	mkdir -p build/fake
	$(WINCXX) -std=c++11 -O1 -shared -static -Wl,--kill-at tests/fake_8940A1.cpp src/machine/simcard.cpp src/core/params.cpp -o $@

# The same with a forbidden instruction in the initialisation, like the XP version on Windows 7.
build/fake/crash.dll: tests/fake_crash.cpp
	mkdir -p build/fake
	$(WINCXX) -O1 -shared -static -Wl,--kill-at $< -o $@
