ifeq ($(origin CXX),default)
ifeq ($(shell uname -s),Darwin)
CXX := clang++
else
CXX := g++
endif
endif
.PHONY: all clean
CXXFLAGS ?= -O2 -std=c++17 -Wall -Wextra -Wno-unused-parameter
SRC := measurements.cpp xml_output.cpp traci.cpp traci_domains.cpp net.cpp lateral.cpp leaderinfo.cpp lanes.cpp link.cpp move.cpp cfmodels.cpp tls.cpp actuated.cpp stops.cpp insert.cpp transfer.cpp lc.cpp sublane.cpp edit.cpp demand.cpp pedrouter.cpp peds.cpp routing.cpp rerouter.cpp parking.cpp rail.cpp jcollision.cpp transport.cpp intermodal.cpp trips.cpp sim.cpp main.cpp
HDR := measurements.hpp xml_output.hpp traci.hpp traci_codec.hpp traci_constants.hpp scene.hpp common.hpp geom.hpp cf.hpp net.hpp ped.hpp pedrouter.hpp model.hpp threadpool.hpp railtypes.hpp intermodal.hpp lc.hpp sublanequery.hpp
# object files per source (make -j compiles them in parallel; every object depends on all headers)
SRC += net_update.cpp net_migration.cpp traci_vehicle.cpp traci_stops.cpp induction.cpp vehicle_output.cpp options.cpp
HDR += net_update.hpp options.hpp vehicle_control.hpp
OBJ := $(SRC:%.cpp=build/%.o)

all: psim2

STATE := state.cpp state_types.cpp state_public.cpp state_xml.cpp state_archive.cpp state_import.cpp state_adjust.cpp
SRC += $(STATE)
OBJ += $(STATE:%.cpp=build/%.o)
$(foreach dir,build build/tsan build/pic,$(addprefix $(dir)/,$(STATE:.cpp=.o))): state.hpp
build/state_archive.o build/tsan/state_archive.o build/pic/state_archive.o: state_fields.inc state_codec.hpp

build/%.o: %.cpp $(HDR)
	@mkdir -p build
	$(CXX) $(CXXFLAGS) -pthread -c -o $@ $<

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
build/pic/%.o: %.cpp $(HDR)
	@mkdir -p build/pic
	$(CXX) $(CXXFLAGS) -pthread -fPIC -c -o $@ $<
endif
inprocess: $(LIB)
$(LIB): $(LIBOBJ)
	$(CXX) $(CXXFLAGS) -pthread $(SHARED) -o $@ $^ -lz -lexpat

TSANFLAGS := -O1 -g -std=c++17 -fsanitize=thread -pthread
build/tsan/%.o: %.cpp $(HDR)
	@mkdir -p build/tsan
	$(CXX) $(TSANFLAGS) -c -o $@ $<

psim2-tsan: $(SRC:%.cpp=build/tsan/%.o)
	$(CXX) $(TSANFLAGS) -o $@ $^ -lz -lexpat

psim2-debug: $(SRC) $(HDR) state_codec.hpp state_fields.inc state.hpp
	$(CXX) -O0 -g -std=c++17 -fsanitize=address,undefined -pthread -o $@ $(SRC) -lz -lexpat

clean:
	rm -rf build psim2 psim2-tsan psim2-debug *.dSYM
