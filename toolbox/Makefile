CXX = g++
CXXFLAGS ?= -O2
CPPFLAGS += -I../app/src/main/cpp -DENAGLO -DENAGAL -DENAQZS -DENACMP -DENAIRN
LDLIBS += -lz -pthread
BUILD_DIR ?= ../build/ionores-spp-toolbox
CORE = ../app/src/main/cpp
SOURCES := $(shell cat core-sources.txt)
OBJECTS := $(addprefix $(BUILD_DIR)/,$(addsuffix .o,$(basename $(SOURCES)))) $(BUILD_DIR)/post.o

.PHONY: all
all: $(BUILD_DIR)/ionores-spp

$(BUILD_DIR)/ionores-spp: $(OBJECTS)
	$(CXX) $(LDFLAGS) -o $@ $^ $(LDLIBS)

$(BUILD_DIR)/%.o: $(CORE)/%.cpp | $(BUILD_DIR)
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) -std=gnu++17 -pthread -MMD -MP -c $< -o $@

$(BUILD_DIR)/post.o: post.cpp | $(BUILD_DIR)
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) -std=gnu++17 -pthread -MMD -MP -c $< -o $@

$(BUILD_DIR):
	mkdir -p $@

-include $(OBJECTS:.o=.d)
