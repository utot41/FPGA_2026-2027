# ==============================================================================
# Zynq-7000 (xc7z020clg400-3) 19-Pin Wrapper Pinout & Timing Constraints (V1.5)
# Hedef #1 (.xdc Kısıtları) & Hedef #3 (Fmax > 150 MHz @ 6.500 ns)
# ==============================================================================

# 1. Saat Kısıtı (153.85 MHz -> 6.500 ns periyot, Fmax > 150 MHz hedefi)
create_clock -period 6.500 -name clk [get_ports clk]

# 2. Fiziksel 19-Pin Yerleşimi (Zybo Z7-20 Bank 34/35 LVCMOS33 Uyumlu)
# Saat & Reset & Kontrol (3 Pin)
set_property -dict {PACKAGE_PIN K17 IOSTANDARD LVCMOS33} [get_ports clk]
set_property -dict {PACKAGE_PIN K18 IOSTANDARD LVCMOS33} [get_ports reset]
set_property -dict {PACKAGE_PIN P16 IOSTANDARD LVCMOS33} [get_ports bus_wr_en]

# Nibble Seçim ve Adres Veriyolu (6 Pin)
set_property -dict {PACKAGE_PIN G15 IOSTANDARD LVCMOS33} [get_ports {bus_nibble_sel[0]}]
set_property -dict {PACKAGE_PIN P15 IOSTANDARD LVCMOS33} [get_ports {bus_nibble_sel[1]}]
set_property -dict {PACKAGE_PIN W13 IOSTANDARD LVCMOS33} [get_ports {bus_addr[0]}]
set_property -dict {PACKAGE_PIN T16 IOSTANDARD LVCMOS33} [get_ports {bus_addr[1]}]
set_property -dict {PACKAGE_PIN V12 IOSTANDARD LVCMOS33} [get_ports {bus_addr[2]}]
set_property -dict {PACKAGE_PIN W16 IOSTANDARD LVCMOS33} [get_ports {bus_addr[3]}]

# 4-Bit Yazma Veriyolu (4 Pin) -> Toplam 13 Giriş Pini
set_property -dict {PACKAGE_PIN J15 IOSTANDARD LVCMOS33} [get_ports {bus_wdata[0]}]
set_property -dict {PACKAGE_PIN H15 IOSTANDARD LVCMOS33} [get_ports {bus_wdata[1]}]
set_property -dict {PACKAGE_PIN V13 IOSTANDARD LVCMOS33} [get_ports {bus_wdata[2]}]
set_property -dict {PACKAGE_PIN U17 IOSTANDARD LVCMOS33} [get_ports {bus_wdata[3]}]

# 4-Bit Okuma Veriyolu + 2 Donanım Kesme Pini (6 Pin -> Toplam 19 I/O Pini)
set_property -dict {PACKAGE_PIN M14 IOSTANDARD LVCMOS33} [get_ports {bus_rdata[0]}]
set_property -dict {PACKAGE_PIN M15 IOSTANDARD LVCMOS33} [get_ports {bus_rdata[1]}]
set_property -dict {PACKAGE_PIN G14 IOSTANDARD LVCMOS33} [get_ports {bus_rdata[2]}]
set_property -dict {PACKAGE_PIN D18 IOSTANDARD LVCMOS33} [get_ports {bus_rdata[3]}]
set_property -dict {PACKAGE_PIN T17 IOSTANDARD LVCMOS33} [get_ports pred_maint_irq]
set_property -dict {PACKAGE_PIN Y17 IOSTANDARD LVCMOS33} [get_ports spectral_anomaly_irq]

# 3. Asenkron GPIO / Pmod Wrapper Pinleri İçin I/O False-Path Kısıtları
# (İç çekirdek 153.85 MHz reg->reg zamanlaması tam olarak doğrulanır)
set_false_path -from [get_ports {reset bus_wr_en bus_nibble_sel[*] bus_addr[*] bus_wdata[*]}]
set_false_path -to   [get_ports {bus_rdata[*] pred_maint_irq spectral_anomaly_irq}]

# 4. Konfigürasyon Voltaj Özellikleri (Bitstream DRC için)
set_property CFGBVS VCCO [current_design]
set_property CONFIG_VOLTAGE 3.3 [current_design]
