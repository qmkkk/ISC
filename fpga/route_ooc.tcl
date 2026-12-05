# Out-of-context single-clock place & route for Invariant-Sufficient Checkpointing
# Matched to project baseline: xc7a100tcsg324-1, 16.5 ns, flatten_hierarchy rebuilt
set part xc7a100tcsg324-1
set root [file normalize [lindex $argv 0]]
set top_mod [lindex $argv 1]
set period [lindex $argv 2]

set_param general.maxThreads 4
create_project -in_memory -part $part

set fp [open [file join $root files.txt] r]
foreach f [split [read $fp] "\n"] {
    set f [string trim $f]
    if {$f ne ""} {
        if {[string match "*.sv" $f]} {
            read_verilog -sv [file join $root $f]
        } else {
            read_verilog [file join $root $f]
        }
    }
}
close $fp

set xdc [file join $root clock.xdc]
set fp [open $xdc w]
puts $fp "create_clock -name main_clk -period $period \[get_ports clk\]"
close $fp
read_xdc $xdc

set synth_cmd [list synth_design -top $top_mod -part $part -flatten_hierarchy rebuilt -mode out_of_context]
set gfp [open [file join $root generics.txt] r]
foreach g [split [read $gfp] "\n"] {
    set g [string trim $g]
    if {$g ne ""} {
        lappend synth_cmd -generic $g
    }
}
close $gfp
eval $synth_cmd

report_utilization -file [file join $root synth_util.rpt]
opt_design
place_design
route_design
report_route_status -file [file join $root route_status.rpt]
report_timing_summary -delay_type min_max -file [file join $root timing.rpt]
report_utilization -file [file join $root util.rpt]
set paths [get_timing_paths -from [all_registers -clock main_clk] -to [all_registers -clock main_clk] -max_paths 1]
if {[llength $paths] == 0} {error "No clocked internal register-to-register path"}
set fp [open [file join $root internal_timing.txt] w]
puts $fp [get_property SLACK $paths]
close $fp
set hpaths [get_timing_paths -hold -from [all_registers -clock main_clk] -to [all_registers -clock main_clk] -max_paths 1]
set fp [open [file join $root internal_hold.txt] w]
puts $fp [get_property SLACK $hpaths]
close $fp
write_checkpoint -force [file join $root routed.dcp]
