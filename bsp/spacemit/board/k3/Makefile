# Makefile for compiling K3 Device Tree Blob
# RT-Smart K3 board DTB build

DTC := dtc
DTC_FLAGS := -I dts -O dtb -@ -q
# The DTS uses C preprocessor includes and macros.  Prefer the configured
# cross-toolchain preprocessor so the generated DTB is independent of host
# compiler headers and predefined macros.
CPP := $(if $(RTT_CPP),$(RTT_CPP),$(if $(RTT_EXEC_PATH),$(RTT_EXEC_PATH)/riscv64-unknown-linux-musl-cpp,riscv64-unknown-linux-musl-cpp))
CPP_FLAGS := -P -nostdinc -undef -D__DTS__ -x assembler-with-cpp -I .

# Source and target files
DTS_SRC := k3-rtthread.dts
DTB_TARGET := k3-rtthread.dtb
DTS_PP := $(DTS_SRC).tmp

.PHONY: all clean

all: $(DTB_TARGET)

$(DTB_TARGET): $(DTS_SRC) spacemit,k3-syscon.h
	@echo "Compiling Device Tree: $< -> $@"
	@set -e; \
	trap 'rm -f "$(DTS_PP)"' EXIT; \
	$(CPP) $(CPP_FLAGS) -o $(DTS_PP) $<; \
	$(DTC) $(DTC_FLAGS) -o $@ $(DTS_PP)
	@echo "DTB compiled successfully: $@"

clean:
	@echo "Cleaning DTB files..."
	@rm -f $(DTB_TARGET) $(DTS_PP) *.lzo
	@echo "Clean complete"

# Show info about the compiled DTB
info: $(DTB_TARGET)
	@echo "DTB file information:"
	@ls -lh $(DTB_TARGET)
	@file $(DTB_TARGET)
