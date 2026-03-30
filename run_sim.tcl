#!/usr/bin/tclsh

# Open project
open_project {prj/lcd_rgb_char.xpr}

# Create simulation fileset if not exists
if {[get_filesets sim_1] eq ""} {
    create_fileset -simset sim_1
}

# Add testbench including all RTL files
add_files -fileset sim_1 {sim/tb_ldpc_decoder_simple.v rtl/ -r}

# Set testbench as top
set_property top tb_ldpc_decoder_simple [get_filesets sim_1]

# Run simulation for a limited time
launch_simulation -simset sim_1
run 100us
close_sim

close_project
