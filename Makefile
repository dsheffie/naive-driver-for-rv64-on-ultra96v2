OBJ = axi.o helper.o saveState.o loadelf.o disassemble.o driver.o command_parsing.o mon.o newport_arm.o sgi_newport.o sgi_ps2.o
CXX = g++
EXE = mips-axi
OPT = -O3 -g
CXXFLAGS = -std=c++11 -g $(OPT) -pthread
DEP = $(OBJ:.o=.d)
LIBS = -lboost_program_options -lcapstone -pthread
# `make F2=1` -> mips-f2, the AWS F2 host build: registers through the CL's OCL BAR,
# DRAM through PCIS (f2_pci.hh), no kernel module.  Run as root on an F2 instance
# after fpga-load-local-image.  `make clean` between the two builds.
ifneq ($(F2),)
CXXFLAGS += -DHENRY_F2
EXE = mips-f2
endif
# the Newport window (--newport-display) needs Xlib; without it mips-axi is headless only
ifneq ($(wildcard /usr/include/X11/Xlib.h),)
CXXFLAGS += -DNEWPORT_X11
LIBS += -lX11
endif
# MAME CHD disk images (--disk foo.chd): needs a built libchdr (vendored in indysim);
# point CHD_DIR at it.  Without it mips-axi takes raw images only.
CHD_DIR ?= libchdr
ifneq ($(wildcard $(CHD_DIR)/build/libchdr-static.a),)
CXXFLAGS += -DHAVE_CHD -I$(CHD_DIR)/include
OBJ += chd_reader.o
LIBS += $(CHD_DIR)/build/libchdr-static.a $(wildcard $(CHD_DIR)/build/deps/zlib-*/libz.a) $(wildcard $(CHD_DIR)/build/deps/lzma-*/liblzma.a) $(wildcard $(CHD_DIR)/build/deps/zstd-*/build/cmake/lib/libzstd.a)
endif
.PHONY: all clean

all: $(EXE) mipsmon

$(EXE) : $(OBJ)
	$(CXX) $(CXXFLAGS) $(OBJ) $(LIBS) -o $(EXE)

mipsmon: mipsmon.cc
	$(CXX) $(CXXFLAGS) mipsmon.cc -o mipsmon -lncurses

%.o: %.cc
	$(CXX) -MMD $(CXXFLAGS) -c $< 

-include $(DEP)

clean:
	rm -rf $(EXE) mipsmon $(OBJ) $(DEP)
