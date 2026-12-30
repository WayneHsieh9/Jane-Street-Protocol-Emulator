# Differential Fuzzing Makefile for ChronoWire (RTL vs sim/iss.py)
SIM ?= icarus
TOPLEVEL_LANG ?= verilog

REPO_ROOT := $(abspath $(CURDIR)/../..)
SRC_DIR := $(REPO_ROOT)/src
PROJECT_SOURCES := cw_pkg.sv sram_bb.v cw_imem_sram.sv cw_fifo.sv cw_crc_lfsr.sv cw_sm_exec.sv cw_sm_barrel.sv

SRAM_MODEL := $(REPO_ROOT)/test/sram_model/RM_IHPSG13_1P_256x16_c2_bm_bist.v $(REPO_ROOT)/test/sram_model/RM_IHPSG13_1P_core_behavioral_bm_bist.v

VERILOG_SOURCES += $(SRAM_MODEL)
VERILOG_SOURCES += $(addprefix $(SRC_DIR)/,$(PROJECT_SOURCES))
VERILOG_SOURCES += $(CURDIR)/tb_diff_fuzz.sv

COMPILE_ARGS += -DFUNCTIONAL -DSIM -I$(SRC_DIR)
TOPLEVEL = tb_diff_fuzz
COCOTB_TEST_MODULES = test_diff_fuzz
SIM_BUILD = $(CURDIR)/sim_build

# Forward optional reproducibility controls
export PYTHONPATH := $(REPO_ROOT):$(PYTHONPATH)
export DIFF_FUZZ_SEED ?= 1337
export CW_FUZZ_PROGS := $(if $(CW_FUZZ_PROGS),$(CW_FUZZ_PROGS),$(if $(DIFF_FUZZ_NUM_SEEDS),$(DIFF_FUZZ_NUM_SEEDS),250))
export DIFF_FUZZ_NUM_SEEDS := $(CW_FUZZ_PROGS)
export DIFF_FUZZ_STEPS ?= 85

include $(shell cocotb-config --makefiles)/Makefile.sim
