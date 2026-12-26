# Differential Fuzzing Makefile for ChronoWire (RTL vs sim/iss.py)
SIM ?= icarus
TOPLEVEL_LANG ?= verilog

REPO_ROOT := $(abspath $(CURDIR)/../..)
SRC_DIR := $(REPO_ROOT)/src
PROJECT_SOURCES := cw_pkg.sv cw_imem.sv cw_fifo.sv cw_crc_lfsr.sv cw_sm_exec.sv cw_sm_barrel.sv

VERILOG_SOURCES += $(addprefix $(SRC_DIR)/,$(PROJECT_SOURCES))
VERILOG_SOURCES += $(CURDIR)/tb_diff_fuzz.sv

COMPILE_ARGS += -I$(SRC_DIR)
TOPLEVEL = tb_diff_fuzz
COCOTB_TEST_MODULES = test_diff_fuzz
SIM_BUILD = $(CURDIR)/sim_build

# Forward optional reproducibility controls
export PYTHONPATH := $(REPO_ROOT):$(PYTHONPATH)
export DIFF_FUZZ_SEED ?= 1337
export DIFF_FUZZ_NUM_SEEDS ?= 100
export DIFF_FUZZ_STEPS ?= 40

include $(shell cocotb-config --makefiles)/Makefile.sim
