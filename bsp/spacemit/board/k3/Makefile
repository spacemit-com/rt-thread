# Makefile for compiling K3 Device Tree Blob
# RT-Smart K3 board DTB build

DTC := dtc
DTC_FLAGS := -I dts -O dtb -@ -q

# Source and target files
DTS_SRC := k3-rtthread.dts
DTB_TARGET := k3-rtthread.dtb

.PHONY: all clean

all: $(DTB_TARGET)

$(DTB_TARGET): $(DTS_SRC)
	@echo "Compiling Device Tree: $< -> $@"
	$(DTC) $(DTC_FLAGS) -o $@ $<
	@echo "DTB compiled successfully: $@"

clean:
	@echo "Cleaning DTB files..."
	@rm -f $(DTB_TARGET) *.lzo
	@echo "Clean complete"

# Show info about the compiled DTB
info: $(DTB_TARGET)
	@echo "DTB file information:"
	@ls -lh $(DTB_TARGET)
	@file $(DTB_TARGET)
