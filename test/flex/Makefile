# Standalone cocotb Makefile for Frozen-RTL Flexibility Sprint (test/flex)
# Leaves test/Makefile and src/ 100% untouched.

SIM ?= icarus
FST ?= -fst
TOPLEVEL_LANG ?= verilog

FLEX_DIR := $(PWD)
TEST_DIR := $(abspath $(PWD)/..)
SRC_DIR  := $(abspath $(PWD)/../../src)

PROJECT_SOURCES = cw_pkg.sv sram_bb.v cw_imem_sram.sv cw_fifo.sv cw_edge_cap.sv cw_host_spi.sv cw_front_end.sv cw_crc_lfsr.sv cw_sm_exec.sv cw_sm_barrel.sv tt_um_wayne_protocol_emulator.sv

SRAM_MODEL = $(TEST_DIR)/sram_model/RM_IHPSG13_1P_256x16_c2_bm_bist.v $(TEST_DIR)/sram_model/RM_IHPSG13_1P_core_behavioral_bm_bist.v
VERILOG_SOURCES += $(SRAM_MODEL)
COMPILE_ARGS    += -DFUNCTIONAL -DSIM

SIM_BUILD       = sim_build/rtl
VERILOG_SOURCES += $(addprefix $(SRC_DIR)/,$(PROJECT_SOURCES))
VERILOG_SOURCES += $(TEST_DIR)/tb.v
COMPILE_ARGS    += -I$(SRC_DIR)

TOPLEVEL = tb
COCOTB_TEST_MODULES = test_flex_protocols

include $(shell cocotb-config --makefiles)/Makefile.sim
