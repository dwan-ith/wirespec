SIM ?= icarus
TOPLEVEL_LANG ?= verilog
SRC_DIR = $(PWD)/../src

ifneq ($(GATES),yes)

SIM_BUILD = sim_build/rtl
VERILOG_SOURCES += $(SRC_DIR)/tt_um_wirespec.v
VERILOG_SOURCES += $(SRC_DIR)/ws_core.v
VERILOG_SOURCES += $(SRC_DIR)/ws_mon_rule.v
VERILOG_SOURCES += $(SRC_DIR)/ws_monitor.v
VERILOG_SOURCES += $(SRC_DIR)/ws_host.v
VERILOG_SOURCES += $(SRC_DIR)/ws_rec.v
COMPILE_ARGS += -DSIM -DFUNCTIONAL

else

SIM_BUILD = sim_build/gl
COMPILE_ARGS += -DGL_TEST -DFUNCTIONAL -DSIM
VERILOG_SOURCES += $(PDK_ROOT)/ihp-sg13cmos5l/libs.ref/sg13cmos5l_io/verilog/sg13cmos5l_io.v
VERILOG_SOURCES += $(PDK_ROOT)/ihp-sg13cmos5l/libs.ref/sg13cmos5l_stdcell/verilog/sg13cmos5l_stdcell.v
VERILOG_SOURCES += $(PDK_ROOT)/ihp-sg13cmos5l/libs.ref/sg13cmos5l_stdcell/verilog/sg13cmos5l_udp.v
VERILOG_SOURCES += $(PWD)/gate_level_netlist.v

endif

# Behavioural models of the IHP SRAM macros (record and program), RTL and GL.
VERILOG_SOURCES += $(PWD)/sram_model/RM_IHPSG13_1P_256x16_c2_bm_bist.v
VERILOG_SOURCES += $(PWD)/sram_model/RM_IHPSG13_1P_512x16_c2_bm_bist.v
VERILOG_SOURCES += $(PWD)/sram_model/RM_IHPSG13_1P_core_behavioral_bm_bist.v

COMPILE_ARGS += -I$(SRC_DIR)
COMPILE_ARGS += -g2012
VERILOG_SOURCES += $(PWD)/tb.v
TOPLEVEL = tb

# The test imports the wirespec package from the repository root.
export PYTHONPATH := $(PWD)/..:$(PYTHONPATH)

COCOTB_TEST_MODULES = test

include $(shell cocotb-config --makefiles)/Makefile.sim
