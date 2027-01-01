export PYTHONPATH := $(PWD):$(PYTHONPATH)
# Makefile for tt_um_hrpf Cocotb RTL & Gate-Level Simulation (IHP SG13CMOS5L)

SIM ?= icarus
FST ?= -fst
TOPLEVEL_LANG ?= verilog
SRC_DIR = $(PWD)/../src

PROJECT_SOURCES = \
	sram_bb.v \
	hrpf_nco.v \
	hrpf_crc.v \
	hrpf_stuffer.v \
	hrpf_fifo.v \
	hrpf_sram_arbiter.v \
	hrpf_token_mailbox.v \
	hrpf_efpga.v \
	hrpf_pinmux.v \
	hrpf_pbe.v \
	hrpf_gtp.v \
	hrpf_spi_host.v \
	project.v

# Behavioral model of IHP 256x64 SRAM macro (for both RTL and GL sim)
SRAM_MODEL = \
	$(PWD)/sram_model/RM_IHPSG13_1P_core_behavioral_bm_bist.v \
	$(PWD)/sram_model/RM_IHPSG13_1P_256x64_c2_bm_bist.v

VERILOG_SOURCES += $(SRAM_MODEL)
COMPILE_ARGS    += -DFUNCTIONAL -DSIM

ifneq ($(GATES),yes)

SIM_BUILD = sim_build/rtl
VERILOG_SOURCES += $(addprefix $(SRC_DIR)/,$(PROJECT_SOURCES))

else

SIM_BUILD = sim_build/gl
COMPILE_ARGS += -DGL_TEST
PDK ?= ihp-sg13cmos5l
PDK_CELL_PREFIX = $(patsubst ihp-%,%,$(PDK))
PDK_LIBS_REF = $(PDK_ROOT)/$(PDK)/libs.ref
VERILOG_SOURCES += $(PDK_LIBS_REF)/$(PDK_CELL_PREFIX)_io/verilog/$(PDK_CELL_PREFIX)_io.v
VERILOG_SOURCES += $(wildcard $(PDK_LIBS_REF)/$(PDK_CELL_PREFIX)_stdcell/verilog/$(PDK_CELL_PREFIX)_udp.v)
VERILOG_SOURCES += $(PDK_LIBS_REF)/$(PDK_CELL_PREFIX)_stdcell/verilog/$(PDK_CELL_PREFIX)_stdcell.v
VERILOG_SOURCES += $(PWD)/gate_level_netlist.v

endif

COMPILE_ARGS += -I$(SRC_DIR)
VERILOG_SOURCES += $(PWD)/tb.v
TOPLEVEL = tb
COCOTB_TEST_MODULES = test_hrpf

include $(shell cocotb-config --makefiles)/Makefile.sim
