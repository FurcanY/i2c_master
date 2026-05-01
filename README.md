# I2C Master IP — Wishbone B4 Arayüzlü

> **Sentezlenebilir I2C Master çekirdeği** — SystemVerilog ile yazılmış,  
> Wishbone Classic B3 register arayüzlü, FIFO destekli, tam özellikli I2C master IP.

## Özellikler

| Özellik | Açıklama |
|---------|----------|
| **I2C Modları** | Standard Mode (100 kHz), Fast Mode (400 kHz) |
| **Adresleme** | 7-bit slave adresleme |
| **Veri Yönü** | Write ve Read işlemleri |
| **FIFO** | TX/RX FIFO (varsayılan 16 byte, parametrik) — FWFT |
| **SCL Üretimi** | Yarım periyot sayacı ile parametrik SCL clock |
| **Clock Stretching** | SCL HIGH sonrası `scl_in` teyidi |
| **Arbitrasyon** | Multi-master arbitrasyon kaybı tespiti |
| **Timeout** | 25 ms sabit zaman aşımı (SYS_CLK_HZ ile hesaplanır) |
| **Bus Arayüzü** | Wishbone Classic B4 — 32-bit, register-tabanlı |
| **Kesme** | 6 IRQ kaynağı, maskelenebilir, RW1C status |
| **Reset** | Asenkron aktif-düşük (`rst_ni`) |

## Mimari

```
┌────────────────────────────────────────────────────────────┐
│                     i2c_wb_wrapper                         │
│                                                            │
│  ┌──────────────┐    ┌──────────────────────────────────┐  │
│  │   Wishbone   │    │         i2c_master               │  │
│  │  Register    │◄──►│                                  │  │
│  │   Arayüzü    │    │  ┌──────┐  ┌──────┐              │  │
│  │              │    │  │TX FIFO│ │RX FIFO│             │  │
│  │  CTRL        │    │  └──┬───┘  └───┬──┘              │  │
│  │  STATUS      │    │     │          │                 │  │
│  │  PRESCALE    │    │  ┌──▼──────────▼──┐              │  │
│  │  TX_DATA     │    │  │    FSM         │              │  │
│  │  RX_DATA     │    │  │ (11 durum)     │              │  │
│  │  SLAVE_ADDR  │    │  └──┬──────────┬──┘              │  │
│  │  IRQ_MASK    │    │     │SCL Gen   │                 │  │
│  │  IRQ_STATUS  │    │     │Clock Str.│                 │  │
│  └──────────────┘    │     │Arb. Det. │                 │  │
│                      │     │Timeout   │                 │  │
│                      └─────┼──────────┼─────────────────┘  │
│                            │          │                    │
└────────────────────────────┼──────────┼────────────────────┘
                             │          │
                         scl_oe_o   sda_oe_o    ← Open-drain çıkışlar
                         scl_in_i   sda_in_i    ← Bus geri okuma
```

## Dosya Yapısı

```
i2c_ip/
├── src/
│   ├── pkg/
│   │   └── i2c_ip_pkg.sv       # Paket: parametreler, enumlar, structlar
│   └── rtl/
│       ├── fifo_parametric.sv   # Parametrik FWFT FIFO
│       ├── i2c_master.sv        # I2C Master çekirdeği (FSM, SCL, FIFO)
│       └── i2c_wb_wrapper.sv    # Wishbone B3 register wrapper
├── tb/
│   ├── i2c_ip_tb.sv            # Verilator testbench
│   └── python/                  # Cocotb testleri (opsiyonel)
├── scripts/
│   └── Makefile.cocotb          # Cocotb build dosyası
├── sim/
│   ├── vcd/                     # VCD dalga formu çıktıları
│   └── logs/                    # Simülasyon logları
├── docs/                        # Ek dokümantasyon
├── Makefile                     # Ana build sistemi
└── README.md                    # Bu dosya
```

## Register Haritası

CPU, I2C master'ı aşağıdaki Wishbone register'ları üzerinden kontrol eder:

| Ofset | İsim | R/W | Açıklama |
|-------|------|-----|----------|
| `0x00` | **CTRL** | RW | Kontrol register'ı |
| `0x04` | **STATUS** | RO | Durum register'ı |
| `0x08` | **PRESCALE** | RW | SCL bölücü (yarım periyot) |
| `0x0C` | **TX_DATA** | WO | TX FIFO yazma |
| `0x10` | **RX_DATA** | RO | RX FIFO okuma |
| `0x14` | **SLAVE_ADDR** | RW | 7-bit hedef slave adresi |
| `0x18` | **IRQ_MASK** | RW | Kesme maskesi |
| `0x1C` | **IRQ_STATUS** | RW1C | Kesme durumu (1 yazarak temizle) |

### CTRL Register (`0x00`) — Bit Alanları

| Bit | İsim | Varsayılan | Açıklama |
|-----|------|-----------|----------|
| `[0]` | EN | 0 | I2C core aktif/pasif |
| `[1]` | START | 0 | START koşulu gönder *(self-clearing)* |
| `[2]` | STOP | 0 | STOP koşulu gönder *(self-clearing)* |
| `[3]` | RD_NWR | 0 | 1=Read, 0=Write |
| `[4]` | ACK | 0 | Read: 1=ACK gönder, 0=NACK gönder |
| `[5]` | SPEED | 0 | 1=Fast Mode (400 kHz), 0=Standard (100 kHz) |
| `[6]` | IE | 0 | Global kesme aktif |
| `[7]` | FIFO_CLR | 0 | TX+RX FIFO temizle *(self-clearing)* |

### STATUS Register (`0x04`) — Bit Alanları

| Bit | İsim | Açıklama |
|-----|------|----------|
| `[0]` | BUSY | Master meşgul (transfer devam ediyor) |
| `[1]` | ACK_ERR | NACK alındı |
| `[2]` | ARB_LOST | Arbitrasyon kaybedildi |
| `[3]` | TIMEOUT | Zaman aşımı oluştu |
| `[4]` | TX_FULL | TX FIFO dolu |
| `[5]` | TX_EMPTY | TX FIFO boş |
| `[6]` | RX_FULL | RX FIFO dolu |
| `[7]` | RX_EMPTY | RX FIFO boş |
| `[8]` | DONE | İşlem tamamlandı (pulse) |

### IRQ Kaynakları

| Bit | İsim |
|-----|------|
| `[0]` | DONE — İşlem tamamlandı |
| `[1]` | ACK_ERR — ACK hatası |
| `[2]` | ARB_LOST — Arbitrasyon kaybı |
| `[3]` | TIMEOUT — Zaman aşımı |
| `[4]` | TX_EMPTY — TX FIFO boşaldı |
| `[5]` | RX_FULL — RX FIFO doldu |

**Kesme formülü:** `irq_o = CTRL[IE] & |(IRQ_STATUS & IRQ_MASK)`

## Open-Drain Çıkış Konvansiyonu

Bu IP open-drain I2C bus modeli kullanır:

```
scl_oe_o = 1 → Hi-Z (pull-up SCL'yi HIGH yapar)
scl_oe_o = 0 → SCL LOW'a sürülür

sda_oe_o = 1 → Hi-Z (pull-up SDA'yı HIGH yapar)
sda_oe_o = 0 → SDA LOW'a sürülür
```

**Dış devre bağlantısı:**
```verilog
// Tri-state buffer (FPGA IOB)
assign SCL_pad = scl_oe_o ? 1'bz : 1'b0;
assign SDA_pad = sda_oe_o ? 1'bz : 1'b0;

// Geri okuma
assign scl_in_i = SCL_pad;
assign sda_in_i = SDA_pad;
```



## Parametreler

Tüm parametreler `i2c_ip_pkg.sv` paketinden gelir ve sentez/simülasyon sırasında override edilebilir:

| Parametre | Varsayılan | Açıklama |
|-----------|-----------|----------|
| `SYS_CLK_HZ` | 50,000,000 | Sistem saat frekansı (Hz) |
| `TX_FIFO_DEPTH` | 16 | TX FIFO derinliği (byte) |
| `RX_FIFO_DEPTH` | 16 | RX FIFO derinliği (byte) |
| `SCL_DIV_STD` | 250 | Standard Mode (100 kHz) prescale |
| `SCL_DIV_FAST` | 62 | Fast Mode (400 kHz) prescale |
| `TIMEOUT_VAL` | 1,250,000 | Timeout eşiği (clock çevrimi) |



---

*Yazar: Furkan Yıldırım*
