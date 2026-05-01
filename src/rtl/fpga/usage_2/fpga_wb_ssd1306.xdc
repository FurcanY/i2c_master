## ============================================================
## Dosya : fpga_wb_ssd1306.xdc
## Hedef : Digilent Cmod A7-35T
## Proje : I2C Wishbone B3 SSD1306 Demo
## Notlar: btn0=reset(A.HIGH), btn1=basla(A.HIGH)
## ============================================================

## 12 MHz Sistem Saati
set_property -dict { PACKAGE_PIN L17 IOSTANDARD LVCMOS33 } [get_ports { clk_i }];
create_clock -add -name sys_clk_pin -period 83.333 -waveform {0 41.666} [get_ports { clk_i }];

## Butonlar (Aktif HIGH — basıldığında VCC)
set_property -dict { PACKAGE_PIN A18 IOSTANDARD LVCMOS33 } [get_ports { btn0 }];
set_property -dict { PACKAGE_PIN B18 IOSTANDARD LVCMOS33 } [get_ports { btn1 }];

## LEDs
##   LED0 (L3)  : Hazır / Tamamlandı
##   LED1 (A16) : Hata (NACK)
set_property -dict { PACKAGE_PIN L3  IOSTANDARD LVCMOS33 } [get_ports { led_o[0] }];
set_property -dict { PACKAGE_PIN A16 IOSTANDARD LVCMOS33 } [get_ports { led_o[1] }];

## I2C — Open-drain (harici 4.7kΩ pull-up gerektirir)
##   PIO10 → SCL (J3 pin)
##   PIO11 → SDA (J1 pin)
set_property -dict { PACKAGE_PIN J3 IOSTANDARD LVCMOS33 PULLUP FALSE DRIVE 4 SLEW SLOW } [get_ports { pio10 }];
set_property -dict { PACKAGE_PIN J1 IOSTANDARD LVCMOS33 PULLUP FALSE DRIVE 4 SLEW SLOW } [get_ports { pio11 }];

## Timing Constraints
set_false_path -from [get_ports { btn0 }]
set_false_path -from [get_ports { btn1 }]
