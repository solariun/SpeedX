# ============================================================================
#  SpeedX - an open, free HF/VHF data protocol and modem, in C++11.
#  SPDX-License-Identifier: MIT
# ----------------------------------------------------------------------------
#  make            the libraries (build/lib), the speedx program and the tools (bin)
#  make test       every tests/test_*.cpp
#  make install    bin/speedx to $(PREFIX)/bin (default /usr/local)
#  Variables: CXX, CXXFLAGS, PREFIX, GRAPHICX=path (default external/Graphicx:
#  the TUI's widgets), AX25TK=path (default external/AX25Toolkit:
#  only tests/test_ax25.cpp needs it; skipped when it is missing), UPDATE=0
#  (do not fetch / update the git submodules first, which every make does)
# ============================================================================
# Submodules: `make` fetches / updates them (recursively) first; `make UPDATE=0` leaves them alone.
UPDATE ?= 1
ifeq ($(UPDATE),1)
ifneq ($(wildcard .git),)
SUBMODULES_UPDATED := $(shell git submodule sync --recursive >/dev/null 2>&1; git submodule update --init --recursive >/dev/null 2>&1 || echo "warning: git submodule update failed (offline?); building with the submodules as they are; UPDATE=0 skips this" >&2)
endif
endif

GRAPHICX ?= external/Graphicx
CXXFLAGS ?= -O2
CXXFLAGS += -std=c++11 -Wall -Wextra -Wpedantic -MMD -MP -Isrc -pthread
APPFLAGS := -I$(GRAPHICX)/include -isystem $(GRAPHICX)/third_party
PREFIX ?= /usr/local

UNAME := $(shell uname -s)
ifeq ($(UNAME),Darwin)
  SYSLIBS := -framework CoreAudio -framework AudioToolbox -framework CoreFoundation -framework IOKit
else
  SYSLIBS := -pthread
endif

SPEEDX_SRCS := $(wildcard src/speedx/*.cpp)
LINK_SRCS   := $(wildcard src/link/*.cpp)
SIM_SRCS    := $(wildcard src/sim/*.cpp)
AUDIO_SRCS  := $(wildcard src/audio/*.cpp)
RADIO_SRCS  := $(wildcard src/radio/*.cpp)
USB_SRCS    := $(wildcard src/usb/*.cpp)
HACKRF_SRCS := $(wildcard src/hackrf/*.cpp)
LIVE_SRCS   := $(wildcard src/live/*.cpp)
APP_SRCS    := $(wildcard src/app/*.cpp)
GFX_SRCS    := $(wildcard $(GRAPHICX)/src/*.cpp)

LIB_SPEEDX := build/lib/libspeedx.a
LIB_LINK   := build/lib/libspeedx-link.a
LIB_SIM    := build/lib/libspeedx-sim.a
LIB_AUDIO  := build/lib/libspeedx-audio.a
LIB_RADIO  := build/lib/libspeedx-radio.a
LIB_USB    := build/lib/libspeedx-usb.a
LIB_HACKRF := build/lib/libspeedx-hackrf.a
LIB_LIVE   := build/lib/libspeedx-live.a
LIB_GFX    := build/lib/libgraphicx.a
# (link order: users before what they use)
LIBS := $(LIB_LIVE) $(LIB_LINK) $(LIB_SPEEDX) $(LIB_SIM) $(LIB_RADIO) $(LIB_HACKRF) $(LIB_USB) $(LIB_AUDIO)

TOOLS := $(patsubst tools/%.cpp,bin/%,$(wildcard tools/*.cpp))

AX25TK ?= external/AX25Toolkit
ifneq ($(wildcard $(AX25TK)/lib/ax25lib.cpp),)
  AX25_OBJ := build/ax25tk/ax25lib.o
  TESTS_SKIP :=
else
  AX25_OBJ :=
  TESTS_SKIP := tests/test_ax25.cpp
endif
TESTS := $(patsubst tests/%.cpp,bin/%,$(filter-out $(TESTS_SKIP),$(wildcard tests/test_*.cpp)))

.PHONY: all libs tools test install clean check-no-render
all: libs bin/speedx tools
libs: $(LIBS)
tools: $(TOOLS)

define LIBRULE
$(1): $(patsubst %.cpp,build/%.o,$(2))
	@mkdir -p $$(dir $$@)
	rm -f $$@ && ar rcs $$@ $$^
endef
$(eval $(call LIBRULE,$(LIB_SPEEDX),$(SPEEDX_SRCS)))
$(eval $(call LIBRULE,$(LIB_LINK),$(LINK_SRCS)))
$(eval $(call LIBRULE,$(LIB_SIM),$(SIM_SRCS)))
$(eval $(call LIBRULE,$(LIB_AUDIO),$(AUDIO_SRCS)))
$(eval $(call LIBRULE,$(LIB_RADIO),$(RADIO_SRCS)))
$(eval $(call LIBRULE,$(LIB_USB),$(USB_SRCS)))
$(eval $(call LIBRULE,$(LIB_HACKRF),$(HACKRF_SRCS)))
$(eval $(call LIBRULE,$(LIB_LIVE),$(LIVE_SRCS)))

$(LIB_GFX): $(patsubst $(GRAPHICX)/%.cpp,build/gfx/%.o,$(GFX_SRCS))
	@mkdir -p $(dir $@)
	rm -f $@ && ar rcs $@ $^

build/gfx/%.o: $(GRAPHICX)/%.cpp
	@mkdir -p $(dir $@)
	$(CXX) $(CXXFLAGS) $(APPFLAGS) -c $< -o $@

build/src/app/%.o: src/app/%.cpp
	@mkdir -p $(dir $@)
	$(CXX) $(CXXFLAGS) $(APPFLAGS) -c $< -o $@

build/%.o: %.cpp
	@mkdir -p $(dir $@)
	$(CXX) $(CXXFLAGS) -c $< -o $@

bin/speedx: $(patsubst %.cpp,build/%.o,$(APP_SRCS)) $(LIBS) $(LIB_GFX)
	@mkdir -p bin
	$(CXX) $(CXXFLAGS) $^ $(SYSLIBS) -o $@

$(AX25_OBJ): $(AX25TK)/lib/ax25lib.cpp
	@mkdir -p $(dir $@)
	$(CXX) $(CXXFLAGS) -I$(AX25TK)/lib -c $< -o $@

build/tests/test_ax25.o: CXXFLAGS += -I$(AX25TK)/lib

bin/test_ax25: build/tests/test_ax25.o $(AX25_OBJ) $(LIBS)
	@mkdir -p bin
	$(CXX) $(CXXFLAGS) $^ $(SYSLIBS) -o $@

bin/test_%: build/tests/test_%.o $(LIBS)
	@mkdir -p bin
	$(CXX) $(CXXFLAGS) $^ $(SYSLIBS) -o $@

bin/%: build/tools/%.o $(LIBS)
	@mkdir -p bin
	$(CXX) $(CXXFLAGS) $^ $(SYSLIBS) -o $@

test: $(TESTS) check-no-render
	@set -e; for t in $(TESTS); do echo "== $$t"; ./$$t | tail -2; done

# The program draws nothing itself: every cell comes from Graphicx widgets.
check-no-render:
	@if grep -nE '\b(Painter|Canvas|Surface|DotCanvas)\b|: *public +(gfx::ui::)?Widget\b|onDrawBackground|onDrawOverlay|onLayout' src/app/*.cpp src/app/*.h 2>/dev/null; then \
	  echo "check-no-render: drawing code in src/app (use Graphicx widgets and layouts)"; exit 1; \
	else echo "check-no-render: src/app has no drawing code"; fi

install: bin/speedx
	install -d $(PREFIX)/bin
	install -m 755 bin/speedx $(PREFIX)/bin/speedx

clean:
	rm -rf build bin

-include $(shell find build -name '*.d' 2>/dev/null)
