CXX = c++
CXXFLAGS = -std=c++17 -Wall -Wextra -Wshadow
EIGEN_INCLUDE = /opt/homebrew/include/eigen3
CPPFLAGS = -Iinclude -isystem $(EIGEN_INCLUDE)
PYTHON = python3

SOURCES = $(wildcard src/*.cpp)
HEADERS = $(wildcard include/*.hpp)

.PHONY: all run plot

all: build/kalman_filter

build/kalman_filter: $(SOURCES) $(HEADERS)
	mkdir -p build
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) $(SOURCES) -o $@

run: build/kalman_filter
	mkdir -p results
	cd results && ../build/kalman_filter

plot: run
	cd results && $(PYTHON) ../scripts/plot_results.py
