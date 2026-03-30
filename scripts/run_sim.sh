#!/bin/bash

cd "e:\\BaiduNetdiskDownload\\ZYNQ_7010_FPGA\\22_lcd_rgb_char\\prj"

# Clean previous runs
rm -rf lcd_rgb_char.sim/sim_1/behav

# Run simulation using Vivado
vivado -mode batch <<EOF
open_project lcd_rgb_char.xpr

# Create simulation fileset if needed
if {[get_filesets -quiet sim_1] eq ""} {
    create_fileset -simset sim_1
}

# Add testbench
add_files -fileset sim_1 ../sim/tb_ldpc_decoder_simple.v

# Set simulation properties
set_property -name {xsim.simulate.runtime} -value {-all} -objects [get_filesets sim_1]

# Run behavioral simulation
launch_simulation -simset sim_1 -mode behavioral

# Wait for simulation to finish
after 3000000

quit
EOF
