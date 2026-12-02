# ============================================================================
#  SpeedX - an open, free HF/VHF data protocol and modem, in C++11.
#  SPDX-License-Identifier: MIT
# ----------------------------------------------------------------------------
#  make            the libraries (build/lib) and the tools (bin)
#  make test       every tests/test_*.cpp
#  Variables: CXX, CXXFLAGS, AX25TK=path (default external/AX25Toolkit:
#  only tests/test_ax25.cpp needs it; skipped when it is missing)
# ============================================================================
CXXFLAGS ?= -O2
CXXFLAGS += -std=c++11 -Wall -Wextra -Wpedantic -MMD -MP -Isrc -pthread

SPEEDX_SRCS := $(wildcard src/speedx/*.cpp)
LINK_SRCS   := $(wildcard src/link/*.cpp)
SIM_SRCS    := $(wildcard src/sim/*.cpp)

LIB_SPEEDX := build/lib/libspeedx.a
LIB_LINK   := build/lib/libspeedx-link.a
LIB_SIM    := build/lib/libspeedx-sim.a
LIBS := $(LIB_LINK) $(LIB_SPEEDX) $(LIB_SIM)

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

.PHONY: all libs tools test clean
all: libs tools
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

build/%.o: %.cpp
	@mkdir -p $(dir $@)
	$(CXX) $(CXXFLAGS) -c $< -o $@

$(AX25_OBJ): $(AX25TK)/lib/ax25lib.cpp
	@mkdir -p $(dir $@)
	$(CXX) $(CXXFLAGS) -I$(AX25TK)/lib -c $< -o $@

build/tests/test_ax25.o: CXXFLAGS += -I$(AX25TK)/lib

bin/test_ax25: build/tests/test_ax25.o $(AX25_OBJ) $(LIBS)
	@mkdir -p bin
	$(CXX) $(CXXFLAGS) $^ -o $@

bin/test_%: build/tests/test_%.o $(LIBS)
	@mkdir -p bin
	$(CXX) $(CXXFLAGS) $^ -o $@

bin/%: build/tools/%.o $(LIBS)
	@mkdir -p bin
	$(CXX) $(CXXFLAGS) $^ -o $@

test: $(TESTS)
	@set -e; for t in $(TESTS); do echo "== $$t"; ./$$t | tail -2; done

clean:
	rm -rf build bin

-include $(shell find build -name '*.d' 2>/dev/null)
