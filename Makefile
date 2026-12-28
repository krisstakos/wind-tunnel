# Needs: g++, make, patch, GLFW 3 and OpenGL headers (Debian/Ubuntu: sudo apt install g++ make patch libglfw3-dev libgl-dev),
# and an OpenCL driver for the graphics card.
CXX ?= g++
FX = build/fluidx3d# the original solver (submodule) with our changes (patch)
FX_ORIGINAL = third_party/fluidx3d/src
FX_PATCH = patches/fluidx3d.patch
UI = third_party/imgui
CXXFLAGS = -std=c++17 -O2 -pthread -MMD -MP -Wno-comment -I$(FX)/OpenCL/include -isystem $(UI) -isystem third_party/cgltf -I$(FX) $(shell pkg-config --cflags glfw3)
LDLIBS = -L$(FX)/OpenCL/lib -lOpenCL $(shell pkg-config --libs glfw3 gl) -ldl
SRC = $(wildcard src/*.cpp) $(wildcard $(UI)/*.cpp $(UI)/backends/*.cpp)
FX_OBJ = $(addprefix $(FX)/,graphics.o info.o kernel.o lbm.o lodepng.o)
OBJ = $(SRC:%.cpp=build/%.o) $(FX_OBJ)

wind-tunnel: $(OBJ)
	$(CXX) -pthread $^ -o $@ $(LDLIBS)
$(SRC:%.cpp=build/%.o): build/%.o: %.cpp $(FX)/.patched
	@mkdir -p $(@D)
	$(CXX) $(CXXFLAGS) -c $< -o $@
$(FX_OBJ): $(FX)/%.o: $(FX)/.patched
	$(CXX) $(CXXFLAGS) -c $(FX)/$*.cpp -o $@
$(FX)/.patched: $(FX_PATCH) $(FX_ORIGINAL)/lbm.cpp
	rm -rf $(FX)
	@mkdir -p build
	cp -r $(FX_ORIGINAL) $(FX)
	patch -s -d $(FX) -p1 < $(FX_PATCH)
	@touch $@
$(FX_ORIGINAL)/lbm.cpp:
	git submodule update --init
test: wind-tunnel
	./wind-tunnel --test
clean:
	rm -rf build wind-tunnel
.PHONY: test clean
-include $(OBJ:.o=.d)
