#!/usr/bin/tclsh

open_project {prj/lcd_rgb_char.xpr}

if {[get_filesets -quiet sim_1] eq ""} {
    create_fileset -simset sim_1
}

add_files -fileset sim_1 {sim/tb_lcd_display_decode_bram_rx.v}
update_compile_order -fileset sim_1

set_property top tb_lcd_display_decode_bram_rx [get_filesets sim_1]
set_property -name {xsim.simulate.runtime} -value {-all} -objects [get_filesets sim_1]

launch_simulation -simset sim_1 -mode behavioral
run -all
close_sim

close_project
