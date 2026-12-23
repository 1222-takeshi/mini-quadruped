CXX ?= g++
CXXFLAGS ?= -std=c++17 -Wall -Wextra -O2

LIB_SRC := leg_ik.cpp gait.cpp posture.cpp
LIB_OBJ := $(LIB_SRC:.cpp=.o)
TEST_BIN := tests/test_main
NANO_TRACE := build/nano_gait_trace

.PHONY: all test clean check-params check-profile stability gait-plot sweep turn servo-command-rates urdf check-urdf

all: $(TEST_BIN)

.PHONY: gait-transition-jumps gait-blend-eval gait-tick-timing

%.o: %.cpp %.hpp
	$(CXX) $(CXXFLAGS) -c $< -o $@

tests/test_main.o: tests/test_main.cpp leg_ik.hpp gait.hpp posture.hpp
	$(CXX) $(CXXFLAGS) -c $< -o $@

$(TEST_BIN): $(LIB_OBJ) tests/test_main.o
	$(CXX) $(CXXFLAGS) $^ -o $@

$(NANO_TRACE): tests/test_nano_gait_trace.cpp gait.cpp leg_ik.cpp gait.hpp leg_ik.hpp \
              firmware/quadruped_nano/quadruped_nano.ino $(wildcard tests/nano_stubs/*.h)
	mkdir -p $(@D)
	$(CXX) $(CXXFLAGS) -I tests/nano_stubs $(filter %.cpp,$^) -o $@

test: $(TEST_BIN) $(NANO_TRACE)
	./$(TEST_BIN)
	./$(NANO_TRACE)

check-params:
	python3 check_params.py

check-profile:
	python3 ../tools/check_profile.py

stability: tools/stability_check.cpp $(LIB_SRC)
	$(CXX) $(CXXFLAGS) $^ -o tools/stability_check
	./tools/stability_check

gait-plot: tools/gait_plot.cpp $(LIB_SRC)
	$(CXX) $(CXXFLAGS) $^ -o tools/gait_plot
	./tools/gait_plot

sweep: tools/gait_sweep.cpp $(LIB_SRC)
	$(CXX) $(CXXFLAGS) $^ -o tools/gait_sweep
	./tools/gait_sweep

turn: tools/turn_check.cpp $(LIB_SRC)
	$(CXX) $(CXXFLAGS) $^ -o tools/turn_check
	./tools/turn_check

servo-command-rates: tools/servo_command_rates.cpp gait.cpp leg_ik.cpp
	$(CXX) $(CXXFLAGS) $^ -o tools/servo_command_rates
	./tools/servo_command_rates

gait-transition-jumps: tools/gait_transition_jumps.cpp gait.cpp leg_ik.cpp
	$(CXX) $(CXXFLAGS) $^ -o tools/gait_transition_jumps
	./tools/gait_transition_jumps

gait-blend-eval: tools/gait_blend_eval.cpp gait.cpp leg_ik.cpp
	$(CXX) $(CXXFLAGS) $^ -o tools/gait_blend_eval
	./tools/gait_blend_eval

gait-tick-timing: tools/gait_tick_timing.cpp firmware/quadruped_nano/quadruped_nano.ino \
                  $(wildcard tests/nano_stubs/*.h)
	$(CXX) $(CXXFLAGS) -I tests/nano_stubs $< -o tools/gait_tick_timing
	./tools/gait_tick_timing

urdf:
	python3 ../tools/make_urdf.py

check-urdf:
	python3 ../tools/check_urdf.py

clean:
	rm -f $(LIB_OBJ) tests/test_main.o $(TEST_BIN) tools/stability_check tools/gait_plot tools/gait_sweep tools/turn_check tools/servo_command_rates
	rm -f tools/gait_transition_jumps tools/gait_blend_eval tools/gait_tick_timing $(NANO_TRACE)
