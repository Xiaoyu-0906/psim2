ifeq ($(origin CXX),default)
ifeq ($(shell uname -s),Darwin)
CXX := clang++
else
CXX := g++
endif
endif
.PHONY: all clean
.DELETE_ON_ERROR:
CXXFLAGS ?= -O2 -std=c++17 -Wall -Wextra -Wno-unused-parameter
SRC := measurements.cpp xml_output.cpp traci.cpp traci_domains.cpp net.cpp lateral.cpp leaderinfo.cpp lanes.cpp link.cpp move.cpp cfmodels.cpp tls.cpp actuated.cpp stops.cpp insert.cpp transfer.cpp lc.cpp sublane.cpp edit.cpp demand.cpp pedrouter.cpp peds.cpp routing.cpp rerouter.cpp parking.cpp rail.cpp jcollision.cpp transport.cpp intermodal.cpp trips.cpp sim.cpp main.cpp
SRC += delay.cpp collision_stop.cpp net_update.cpp net_migration.cpp traci_vehicle.cpp traci_stops.cpp induction.cpp vehicle_output.cpp options.cpp
SRC += state.cpp state_types.cpp state_public.cpp state_xml.cpp state_archive.cpp state_import.cpp state_adjust.cpp
SRC += signal_programs.cpp live_roads.cpp live_access.cpp live_walks.cpp
OBJ := $(SRC:%.cpp=build/%.o)
TSANOBJ := $(SRC:%.cpp=build/tsan/%.o)

all: psim2

build/%.o: %.cpp Makefile
	@mkdir -p build
	$(CXX) $(CXXFLAGS) -pthread -MMD -MP -c -o $@ $<

psim2: $(OBJ)
	$(CXX) $(CXXFLAGS) -pthread -o $@ $(OBJ) -lz -lexpat

# Optional local TraCI library. Mach-O already uses position-independent code.
.PHONY: inprocess
LIBSRC := $(filter-out main.cpp,$(SRC)) inprocess.cpp
ifeq ($(shell uname -s),Darwin)
LIB := build/libpsim2.dylib
LIBOBJ := $(LIBSRC:%.cpp=build/%.o)
SHARED := -dynamiclib
else
LIB := build/libpsim2.so
LIBOBJ := $(LIBSRC:%.cpp=build/pic/%.o)
SHARED := -shared
build/pic/%.o: %.cpp Makefile
	@mkdir -p build/pic
	$(CXX) $(CXXFLAGS) -pthread -fPIC -MMD -MP -c -o $@ $<
endif
inprocess: $(LIB)
$(LIB): $(LIBOBJ)
	$(CXX) $(CXXFLAGS) -pthread $(SHARED) -o $@ $^ -lz -lexpat

TSANFLAGS := -O1 -g -std=c++17 -fsanitize=thread -pthread
build/tsan/%.o: %.cpp Makefile
	@mkdir -p build/tsan
	$(CXX) $(TSANFLAGS) -MMD -MP -c -o $@ $<

psim2-tsan: $(TSANOBJ)
	$(CXX) $(TSANFLAGS) -o $@ $^ -lz -lexpat

psim2-debug: $(SRC) $(wildcard *.hpp *.inc) Makefile
	$(CXX) -O0 -g -std=c++17 -fsanitize=address,undefined -pthread -o $@ $(SRC) -lz -lexpat

# A direct client of the optional shared library. Exercise the exported
# declarations in both C and C++ without requiring the Python packages.
build/inprocess_abi: ../tests/inprocess_abi.cpp ../experimental/inprocess/psim2.h traci_codec.hpp $(LIB)
	$(CXX) $(CXXFLAGS) -pthread -I. -o $@ $< $(LIB)

.PHONY: check-inprocess
check-inprocess: build/inprocess_abi
	$(CC) -std=c11 -Wall -Wextra -Werror -x c -fsyntax-only ../experimental/inprocess/psim2.h
	@set -eu; work=$$(mktemp -d "$${TMPDIR:-/tmp}/psim2-embed.XXXXXXXX"); \
	trap 'rm -rf -- "$$work"' EXIT; \
	$< ../examples/grid3x3/scene.psim2 "$$work"

# Link the regression against the same objects as the simulator.
build/network_approaches: ../tests/network_approaches.cpp $(filter-out build/main.o,$(OBJ))
	$(CXX) $(CXXFLAGS) -pthread -I. -o $@ $^ -lz -lexpat

.PHONY: check-network
check-network: build/network_approaches
	@set -eu; work=$$(mktemp -d "$${TMPDIR:-/tmp}/psim2-check.XXXXXXXX"); \
	trap 'rm -rf -- "$$work"' EXIT; \
	(cd "$$work"; "$(CURDIR)/$<" "$(CURDIR)/../examples/grid3x3/scene.psim2")

# GCC and Clang write one dependency file alongside each object. Keep
# executable, shared-library and sanitizer dependencies separate. Refresh
# objects left by a previous build system even if their timestamps are newer.
OBJECTS := $(sort $(OBJ) $(LIBOBJ) $(TSANOBJ))
DEPS := $(OBJECTS:.o=.d)
MISSING_DEPS := $(filter-out $(patsubst %.d,%.o,$(wildcard $(DEPS))),$(OBJECTS))
ifneq ($(strip $(MISSING_DEPS)),)
.PHONY: refresh-dependencies
$(MISSING_DEPS): refresh-dependencies
endif
-include $(DEPS)

clean:
	rm -rf build psim2 psim2-tsan psim2-debug *.dSYM
