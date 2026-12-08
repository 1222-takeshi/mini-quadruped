CXX ?= g++
CXXFLAGS ?= -std=c++17 -Wall -Wextra -O2

LIB_SRC := leg_ik.cpp gait.cpp posture.cpp
LIB_OBJ := $(LIB_SRC:.cpp=.o)
TEST_BIN := tests/test_main

.PHONY: all test clean check-params stability sweep turn urdf check-urdf

all: $(TEST_BIN)

%.o: %.cpp %.hpp
	$(CXX) $(CXXFLAGS) -c $< -o $@

tests/test_main.o: tests/test_main.cpp leg_ik.hpp gait.hpp posture.hpp
	$(CXX) $(CXXFLAGS) -c $< -o $@

$(TEST_BIN): $(LIB_OBJ) tests/test_main.o
	$(CXX) $(CXXFLAGS) $^ -o $@

test: $(TEST_BIN)
	./$(TEST_BIN)

check-params:
	python3 check_params.py

stability: tools/stability_check.cpp $(LIB_SRC)
	$(CXX) $(CXXFLAGS) $^ -o tools/stability_check
	./tools/stability_check

sweep: tools/gait_sweep.cpp $(LIB_SRC)
	$(CXX) $(CXXFLAGS) $^ -o tools/gait_sweep
	./tools/gait_sweep

turn: tools/turn_check.cpp $(LIB_SRC)
	$(CXX) $(CXXFLAGS) $^ -o tools/turn_check
	./tools/turn_check

urdf:
	python3 ../tools/make_urdf.py

check-urdf:
	python3 ../tools/check_urdf.py

clean:
	rm -f $(LIB_OBJ) tests/test_main.o $(TEST_BIN) tools/stability_check tools/gait_sweep tools/turn_check
