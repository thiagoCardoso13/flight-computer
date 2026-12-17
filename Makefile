CXX ?= c++
CXXFLAGS ?= -O2
WARN = -std=c++17 -Wall -Wextra -Wpedantic -Wshadow -Wconversion -Werror
CPPFLAGS = -Iinclude -Ihost
CORE_FLAGS = -fno-exceptions -fno-rtti

build/flight_computer.o: src/flight_computer.cpp include/fc/*.hpp
	@mkdir -p build
	$(CXX) $(WARN) $(CXXFLAGS) $(CPPFLAGS) $(CORE_FLAGS) -c $< -o $@

build/%: host/%.cpp host/sim.cpp host/sim.hpp build/flight_computer.o
	$(CXX) $(WARN) $(CXXFLAGS) $(CPPFLAGS) $< host/sim.cpp build/flight_computer.o -o $@


build/test_runner: tests/test_main.cpp host/sim.cpp host/sim.hpp build/flight_computer.o
	$(CXX) $(WARN) $(CXXFLAGS) $(CPPFLAGS) $< host/sim.cpp build/flight_computer.o -o $@

test: build/test_runner
	./build/test_runner

# Tests again with address and undefined-behaviour checks.
sanitize:
	@mkdir -p build
	$(CXX) $(WARN) -O1 -g -fsanitize=address,undefined -fno-sanitize-recover=all $(CPPFLAGS) \
		tests/test_main.cpp host/sim.cpp src/flight_computer.cpp -o build/test_sanitized
	./build/test_sanitized

# The core must not reach for the heap or for exceptions.
no-heap: build/flight_computer.o
	@! nm -u build/flight_computer.o | grep -E '_Zn|_Zd|__Zn|__Zd|malloc|calloc|realloc|__cxa_throw'

clean:
	rm -rf build

.PHONY: test sanitize no-heap clean

# Rebuilds the report page from the committed results and one simulated flight.
report: build/campaign
	./build/campaign --trace 9 3 > docs/trace.csv
	python3 scripts/build_report.py

.PHONY: report
