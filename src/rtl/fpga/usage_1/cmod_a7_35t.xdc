## 12 MHz System Clock
set_property -dict { PACKAGE_PIN L17 IOSTANDARD LVCMOS33 } [get_ports { sysclk }];
create_clock -add -name sys_clk_pin -period 83.333 -waveform {0 41.666} [get_ports { sysclk }];

## Buttons
set_property -dict { PACKAGE_PIN A18 IOSTANDARD LVCMOS33 } [get_ports { btn0 }];

## LEDs
set_property -dict { PACKAGE_PIN L3    IOSTANDARD LVCMOS33 } [get_ports { led_o[0] }];
set_property -dict { PACKAGE_PIN A16   IOSTANDARD LVCMOS33 } [get_ports { led_o[1] }];

## PIO10 and PIO11 (I2C)
# SCL -> PIO10 (J3) 
set_property -dict { PACKAGE_PIN J3 IOSTANDARD LVCMOS33 PULLUP FALSE } [get_ports { pio10 }];

# SDA -> PIO11 (J1)
set_property -dict { PACKAGE_PIN J1 IOSTANDARD LVCMOS33 PULLUP FALSE } [get_ports { pio11 }];
