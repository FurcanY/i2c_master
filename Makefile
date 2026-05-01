# --- Derleyici ve Araç Tanımlamaları --- #
VERILATOR := verilator
GTKWAVE   := gtkwave

# --- Dosya Yolları --- #
PKG_SRC     := $(wildcard ./src/pkg/*.sv)
RTL_SRC     := ./src/rtl/fifo_parametric.sv \
               ./src/rtl/i2c_master.sv \
               ./src/rtl/i2c_wb_wrapper.sv
TB_SRC      := ./tb/i2c_ip_tb.sv

VCD_DIR     := ./sim/vcd
VCD_FILE    := $(VCD_DIR)/trace.vcd
LOG_DIR     := ./sim/logs

# --- Verilator Ortak Bayraklar --- #
V_FLAGS_COMMON := -Wall --trace --assert --timing \
           -Wno-CASEINCOMPLETE -Wno-MULTIDRIVEN -Wno-UNUSEDSIGNAL -Wno-TIMESCALEMOD \
           -Wno-WIDTHEXPAND -Wno-WIDTHTRUNC -Wno-UNUSEDPARAM -Wno-INITIALDLY \
           -Wno-SYNCASYNCNET -Wno-IMPORTSTAR -Wno-VARHIDDEN \
           -DI2C_IP_DEBUG

# Orijinal TB bayrakları
V_FLAGS     := $(V_FLAGS_COMMON) --top-module i2c_ip_tb

# SSD1306 Wishbone TB bayrakları
TB_SSD1306  := ./tb/i2c_wb_ssd1306_tb.sv
V_FLAGS_SSD := $(V_FLAGS_COMMON) --top-module i2c_wb_ssd1306_tb

# --------------------------------------------------
#  HEDEFLER (TARGETS)
# --------------------------------------------------

.PHONY: all lint build run wave clean cocotb \
        lint-ssd build-ssd run-ssd wave-ssd

all: run

# 1. LINT
lint:
	$(VERILATOR) --lint-only $(V_FLAGS) $(PKG_SRC) $(RTL_SRC) $(TB_SRC)

# 2. BUILD
build: lint
	@mkdir -p $(VCD_DIR) $(LOG_DIR)
	$(VERILATOR) --binary $(V_FLAGS) \
	    -j 0 \
	    $(PKG_SRC) $(RTL_SRC) $(TB_SRC) \
	    --Mdir obj_dir_i2c_ip

# 3. RUN (Terminal + Log)
run: build
	@echo "Simulasyon basliyor..."
	./obj_dir_i2c_ip/Vi2c_ip_tb +trace | tee $(LOG_DIR)/sim.log

# 4. WAVE
wave:
	@if [ -f $(VCD_FILE) ]; then $(GTKWAVE) $(VCD_FILE); else echo "VCD bulunamadi!"; fi

# ── SSD1306 Wishbone B3 Testbench ─────────────────────────────────────────
lint-ssd:
	$(VERILATOR) --lint-only $(V_FLAGS_SSD) $(PKG_SRC) $(RTL_SRC) $(TB_SSD1306)

build-ssd: lint-ssd
	@mkdir -p $(VCD_DIR) $(LOG_DIR)
	$(VERILATOR) --binary $(V_FLAGS_SSD) \
	    -j 0 \
	    $(PKG_SRC) $(RTL_SRC) $(TB_SSD1306) \
	    --Mdir obj_dir_ssd1306

run-ssd: build-ssd
	@echo "SSD1306 simulasyonu basliyor..."
	./obj_dir_ssd1306/Vi2c_wb_ssd1306_tb +trace | tee $(LOG_DIR)/ssd1306_sim.log

wave-ssd:
	@if [ -f $(VCD_DIR)/ssd1306_trace.vcd ]; then \
	    $(GTKWAVE) $(VCD_DIR)/ssd1306_trace.vcd; \
	else echo "SSD1306 VCD bulunamadi!"; fi

# 5. COCOTB
cocotb:
	@mkdir -p $(LOG_DIR)
	rm -rf sim_build
	$(MAKE) -f ./scripts/Makefile.cocotb > $(LOG_DIR)/cocotb.log 2>&1
	@echo "📝 Cocotb logları $(LOG_DIR)/cocotb.log içine kaydedildi."

# 6. CLEAN
clean:
	rm -rf obj_dir_i2c_ip obj_dir_ssd1306 sim_build $(VCD_DIR) $(LOG_DIR) results.xml
