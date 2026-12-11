# Builds and runs the PC tools: the engine's tests and the renderers. This is only for your
# computer; the firmware is built with ESP-IDF instead (see README.md).
#
#   make check                     run every test (prints OK when they all pass)
#   make video MODE=idle SECS=20   render build/idle.mp4 (needs ffmpeg); see tools/render_video.cpp for modes
#   make sheet MODE=faces          render build/faces.ppm, a contact sheet; see tools/render_sheet.cpp
#   make clean
#
# Any C++17 compiler works. On Linux you might want CXX=g++ CC=gcc.

CXX      ?= clang++
CC       ?= cc
CXXFLAGS ?= -std=c++17 -O2 -fno-exceptions -fno-rtti -Wall
CFLAGS   ?= -std=gnu17 -O2
B        := build

ENGINE := $(wildcard core/src/*.cpp)
HEADERS := $(wildcard core/include/*.h core/src/*.h core/src/*.inc)
INC    := -Icore/include -Icore/src
CHECKS := tools/core_check.cpp tools/memory_check.cpp tools/voice_check.cpp tools/device_check.cpp tools/listen_check.cpp

MODE ?= idle
SECS ?= 20
SIZE ?= 466

.PHONY: check video sheet clean

check: $(B)/core_check $(B)/power_check $(B)/custom_check
	$(B)/core_check
	$(B)/power_check
	$(B)/custom_check

$(B)/core_check: $(ENGINE) $(CHECKS) $(HEADERS) | $(B)
	$(CXX) $(CXXFLAGS) $(INC) $(ENGINE) $(CHECKS) -o $@

# power_check also tests two of the firmware's own C files (power.c and orient.c)
$(B)/power_check: $(ENGINE) tools/power_check.cpp firmware/main/power.c firmware/main/orient.c $(HEADERS) | $(B)
	$(CC) $(CFLAGS) -c -Icore/include firmware/main/power.c -o $(B)/pc_power.o
	$(CC) $(CFLAGS) -c firmware/main/orient.c -o $(B)/pc_orient.o
	$(CXX) $(CXXFLAGS) $(INC) -Ifirmware/main $(ENGINE) tools/power_check.cpp $(B)/pc_power.o $(B)/pc_orient.o -o $@

# custom_check builds Hex packs (the customiser's animations) and plays them through the engine
$(B)/custom_check: $(ENGINE) tools/custom_check.cpp $(HEADERS) | $(B)
	$(CXX) $(CXXFLAGS) $(INC) $(ENGINE) tools/custom_check.cpp -o $@

$(B)/render_video: $(ENGINE) tools/render_video.cpp $(HEADERS) | $(B)
	$(CXX) $(CXXFLAGS) $(INC) $(ENGINE) tools/render_video.cpp -o $@

$(B)/render_sheet: $(ENGINE) tools/render_sheet.cpp $(HEADERS) | $(B)
	$(CXX) $(CXXFLAGS) $(INC) $(ENGINE) tools/render_sheet.cpp -o $@

video: $(B)/render_video
	$(B)/render_video $(MODE) $(SECS) $(SIZE) | ffmpeg -y -loglevel error -f rawvideo -pix_fmt rgb24 \
		-s $(SIZE)x$(SIZE) -r 60 -i - -pix_fmt yuv420p -crf 18 $(B)/$(MODE).mp4
	@echo "wrote $(B)/$(MODE).mp4"

sheet: $(B)/render_sheet
	$(B)/render_sheet $(B)/$(MODE).ppm $(MODE)
	@echo "wrote $(B)/$(MODE).ppm"

$(B):
	mkdir -p $(B)

clean:
	rm -rf $(B)
