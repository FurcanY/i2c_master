// =============================================================================
// Dosya    : i2c_wb_wrapper.sv
// Proje    : I2C Master IP — Wishbone B3 Arayüzü
// Yazar    : Furkan Yıldırım
// Açıklama : i2c_master.sv çekirdeğini Wishbone Classic B3 protokolüne
//            bağlayan register-tabanlı wrapper.
//
//  Wishbone Özellikleri:
//  ─ Classic Single Read/Write (STALL yok, pipeline yok)
//  ─ 32-bit veri yolu, 8-bit adres alanı (byte adres, 4'er hizalı)
//  ─ Tek çevrimlik ACK (ack_o, 1 çevrim HIGH)
//  ─ Geçersiz adres → err_o yanıtı
//  ─ Master STB'yi ACK/ERR gelene kadar çekili tutar (B3 kuralı)
//  ─ Asenkron aktif-low reset (rst_ni)
//
//  Register Haritası (i2c_pkg.sv'den):
//  ┌──────┬────────────┬─────┬──────────────────────────────────────────┐
//  │ Ofst │ İsim       │ R/W │ Bit Alanları                             │
//  ├──────┼────────────┼─────┼──────────────────────────────────────────┤
//  │ 0x00 │ CTRL       │ RW  │ [0]=EN [1]=START [2]=STOP [3]=RD_NWR   │
//  │      │            │     │ [4]=ACK [5]=FAST [6]=IE [7]=FIFO_CLR   │
//  ├──────┼────────────┼─────┼──────────────────────────────────────────┤
//  │ 0x04 │ STATUS     │ RO  │ [0]=BUSY [1]=ACK_ERR [2]=ARB_LOST      │
//  │      │            │     │ [3]=TIMEOUT [4]=TX_FULL [5]=TX_EMPTY   │
//  │      │            │     │ [6]=RX_FULL [7]=RX_EMPTY [8]=DONE      │
//  ├──────┼────────────┼─────┼──────────────────────────────────────────┤
//  │ 0x08 │ PRESCALE   │ RW  │ [7:0]=SCL yarım periyot sayacı         │
//  ├──────┼────────────┼─────┼──────────────────────────────────────────┤
//  │ 0x0C │ TX_DATA    │ WO  │ [7:0]=TX FIFO'ya yazılacak byte         │
//  ├──────┼────────────┼─────┼──────────────────────────────────────────┤
//  │ 0x10 │ RX_DATA    │ RO  │ [7:0]=RX FIFO'dan okunan byte           │
//  ├──────┼────────────┼─────┼──────────────────────────────────────────┤
//  │ 0x14 │ SLAVE_ADDR │ RW  │ [6:0]=7-bit slave adresi                │
//  ├──────┼────────────┼─────┼──────────────────────────────────────────┤
//  │ 0x18 │ IRQ_MASK   │ RW  │ [5:0]=Kesme maskesi                     │
//  ├──────┼────────────┼─────┼──────────────────────────────────────────┤
//  │ 0x1C │ IRQ_STATUS │RW1C │ [5:0]=Kesme durumu (1 yaz → temizle)   │
//  └──────┴────────────┴─────┴──────────────────────────────────────────┘
//
//  CPU Kullanım Akışı (Write örneği):
//  1. TX_DATA'ya yazılacak byte(lar)ı yaz (FIFO dolana kadar)
//  2. SLAVE_ADDR'a hedef adresi yaz
//  3. CTRL'ye EN=1, RD_NWR=0, START=1 yaz
//  4. STATUS[BUSY]=0 veya IRQ[DONE] bekle
//  5. STATUS[ACK_ERR] kontrol et
//
//  CPU Kullanım Akışı (Read örneği):
//  1. SLAVE_ADDR'a hedef adresi yaz
//  2. CTRL'ye EN=1, RD_NWR=1, ACK=1 (devam), START=1 yaz
//  3. IRQ[DONE] veya STATUS[RX_EMPTY]=0 bekle
//  4. RX_DATA'yı oku (her okumada FIFO'dan 1 byte çıkar)
//  5. Son byte için CTRL'ye STOP=1 veya ACK=0 yaz
// =============================================================================

`timescale 1ns / 1ps

import i2c_ip_pkg::*;

module i2c_wb_wrapper #(
    parameter int SYS_CLK_HZ    = i2c_ip_pkg::SYS_CLK_HZ,
    parameter int TX_FIFO_DEPTH = i2c_ip_pkg::TX_FIFO_DEPTH,
    parameter int RX_FIFO_DEPTH = i2c_ip_pkg::RX_FIFO_DEPTH
) (
    // =========================================================================
    // Sistem
    // =========================================================================
    input  logic        clk_i,
    input  logic        rst_ni,     // Asenkron aktif-low reset

    // =========================================================================
    // Wishbone Classic B3 — Slave Arayüzü
    // =========================================================================
    // Wishbone işareti sözleşmesi: _i = master→slave, _o = slave→master
    input  logic [31:0] wb_dat_i,   // Yazma verisi (master → slave)
    input  logic [7:0]  wb_adr_i,   // Adres (byte, 4-hizalı)
    input  logic        wb_we_i,    // Write Enable
    input  logic        wb_stb_i,   // Strobe: geçerli istek
    input  logic        wb_cyc_i,   // Cycle: bus aktif
    input  logic [3:0]  wb_sel_i,   // Byte Select (tam 32-bit için 4'b1111)
    output logic [31:0] wb_dat_o,   // Okuma verisi (slave → master)
    output logic        wb_ack_o,   // Transfer onayı (1 çevrim)
    output logic        wb_err_o,   // Hata yanıtı (geçersiz adres)
    // NOT: wb_stall_o B3'te yoktur; master ACK/ERR gelene kadar STB'yi tutar

    // =========================================================================
    // Kesme Çıkışı
    // =========================================================================
    output logic        irq_o,      // Aktif-HIGH kesme çıkışı

    // =========================================================================
    // I2C Bus (dış tri-state buffer'a bağlanır)
    // =========================================================================
    input  logic        scl_in_i,
    input  logic        sda_in_i,
    output logic        scl_oe_o,   // 1=Hi-Z, 0=LOW sür
    output logic        sda_oe_o
);

// =============================================================================
// REGISTER TANIMLARI
// =============================================================================

    // CTRL Register [7:0]
    logic [7:0]  ctrl_reg_q;
    // Kısa isimler (okunabilirlik için)
    logic        ctrl_en;       // = ctrl_reg_q[CTRL_EN_BIT]
    logic        ctrl_start;    // = ctrl_reg_q[CTRL_START_BIT]   — self-clearing
    logic        ctrl_stop;     // = ctrl_reg_q[CTRL_STOP_BIT]    — self-clearing
    logic        ctrl_rnw;      // = ctrl_reg_q[CTRL_RD_NWR_BIT]
    logic        ctrl_ack;      // = ctrl_reg_q[CTRL_ACK_BIT]
    logic        ctrl_fast;     // = ctrl_reg_q[CTRL_SPEED_BIT]
    logic        ctrl_ie;       // = ctrl_reg_q[CTRL_IE_BIT]
    logic        ctrl_fifo_clr; // = ctrl_reg_q[CTRL_FIFO_CLR_BIT] — self-clearing

    assign ctrl_en       = ctrl_reg_q[CTRL_EN_BIT];
    assign ctrl_start    = ctrl_reg_q[CTRL_START_BIT];
    assign ctrl_stop     = ctrl_reg_q[CTRL_STOP_BIT];
    assign ctrl_rnw      = ctrl_reg_q[CTRL_RD_NWR_BIT];
    assign ctrl_ack      = ctrl_reg_q[CTRL_ACK_BIT];
    assign ctrl_fast     = ctrl_reg_q[CTRL_SPEED_BIT];
    assign ctrl_ie       = ctrl_reg_q[CTRL_IE_BIT];
    assign ctrl_fifo_clr = ctrl_reg_q[CTRL_FIFO_CLR_BIT];

    // PRESCALE Register [7:0]
    // Varsayılan: Standard Mode = 250 (SCL_DIV_STD)
    logic [7:0]  prescale_reg_q;

    // SLAVE_ADDR Register [6:0]
    logic [6:0]  addr_reg_q;

    // IRQ_MASK Register [IRQ_W-1:0]
    logic [IRQ_W-1:0] irq_mask_q;

    // IRQ_STATUS Register [IRQ_W-1:0] — RW1C
    logic [IRQ_W-1:0] irq_stat_q;

// =============================================================================
// I2C MASTER ÖRNEKLEME
// =============================================================================

    // Master'a giden kontrol sinyalleri
    logic        i2c_start_s;      // 1 çevrimlik nabız (Wishbone yazmasından türer)
    logic        i2c_stop_s;
    logic [7:0]  i2c_prescale_s;

    // Master'dan gelen durum sinyalleri
    logic        i2c_busy;
    logic        i2c_done;
    logic        i2c_ack_error;
    logic        i2c_arb_lost;
    logic        i2c_timeout;
    logic        i2c_tx_full;
    logic        i2c_tx_empty;
    logic        i2c_rx_full;
    logic        i2c_rx_empty;

    // TX FIFO bağlantısı
    logic [7:0]  tx_data_s;
    logic        tx_valid_s;
    logic        tx_ready_s;

    // RX FIFO bağlantısı
    logic [7:0]  rx_data_s;
    logic        rx_valid_s;
    logic        rx_ready_s;

    // Prescale: fast_mode=1 → FAST değeri, 0 → prescale register değeri
    // CPU prescale register'ını doğrudan set edebilir (FAST/STD otomatik değil)
    // veya CTRL[SPEED] ile önceden hesaplanmış değer seçilebilir.
    assign i2c_prescale_s = ctrl_fast ?
                            SCL_DIV_FAST[7:0] :  // Paket sabitinden
                            prescale_reg_q;      // CPU'nun yazdığı değer

    i2c_master #(
        .SYS_CLK_HZ    (SYS_CLK_HZ),
        .DEF_PRESCALE  (SCL_DIV_STD),
        .TX_FIFO_DEPTH (TX_FIFO_DEPTH),
        .RX_FIFO_DEPTH (RX_FIFO_DEPTH)
    ) u_i2c_master (
        .clk_i          (clk_i),
        .rst_ni         (rst_ni),
        // Kontrol
        .prescale_i     (i2c_prescale_s),
        .en_i           (ctrl_en),
        .start_i        (i2c_start_s),
        .stop_i         (i2c_stop_s),
        .read_nwrite_i  (ctrl_rnw),
        .ack_ctrl_i     (ctrl_ack),
        .addr_i         (addr_reg_q),
        .fifo_clr_i     (ctrl_fifo_clr),
        // TX FIFO
        .tx_data_i      (tx_data_s),
        .tx_valid_i     (tx_valid_s),
        .tx_ready_o     (tx_ready_s),
        // RX FIFO
        .rx_data_o      (rx_data_s),
        .rx_valid_o     (rx_valid_s),
        .rx_ready_i     (rx_ready_s),
        // Durum
        .busy_o         (i2c_busy),
        .done_o         (i2c_done),
        .ack_error_o    (i2c_ack_error),
        .arb_lost_o     (i2c_arb_lost),
        .timeout_o      (i2c_timeout),
        .tx_full_o      (i2c_tx_full),
        .tx_empty_o     (i2c_tx_empty),
        .rx_full_o      (i2c_rx_full),
        .rx_empty_o     (i2c_rx_empty),
        // I2C Bus
        .scl_in_i       (scl_in_i),
        .sda_in_i       (sda_in_i),
        .scl_oe_o       (scl_oe_o),
        .sda_oe_o       (sda_oe_o)
    );

// =============================================================================
// WİSHBONE REGISTER ERİŞİM LOJİĞİ (B3 Classic)
// =============================================================================
//
// B3 El Sıkışma: master CYC & STB atar → slave ACK/ERR ile yanıtlar (1 çevrim)
//                master ACK/ERR görene kadar STB'yi sabit tutar
// Yazma (we=1): Register'a yaz
// Okuma (we=0): Register'dan oku (wb_dat_o'ya ata)
//
// TX_DATA yazma: tx_valid_s = 1 (FIFO'ya gider)
// RX_DATA okuma: rx_ready_s = 1 (FIFO'dan tüketir)
// START/STOP: CTRL[1]/CTRL[2] → 1 çevrimlik nabıza çevrilir (self-clearing)
// FIFO_CLR: CTRL[7] → 1 çevrimlik nabız (self-clearing)

    // Wishbone işlem sinyalleri
    logic wb_req;       // COMB: Geçerli Wishbone isteği
    logic wb_write;     // COMB: Yazma isteği
    logic wb_read;      // COMB: Okuma isteği
    logic wb_addr_ok;   // COMB: Geçerli adres

    assign wb_req   = wb_cyc_i && wb_stb_i;
    assign wb_write = wb_req && wb_we_i;
    assign wb_read  = wb_req && !wb_we_i;

    // Geçerli adres kontrolü (tanımlı 8 register × 4 byte = 0x00..0x1C)
    assign wb_addr_ok = (wb_adr_i <= 8'h1C) && (wb_adr_i[1:0] == 2'b00);
    //                                          ↑ 4-byte hizalama zorunlu

    // START/STOP: CTRL yazmasında bit set edilirse tek çevrim nabız üret
    // Nabız: Wishbone yazma olduğu çevrimde 1, sonrasında CTRL self-clear
    assign i2c_start_s = wb_write &&
                         (wb_adr_i == WB_ADDR_CTRL) &&
                         wb_dat_i[CTRL_START_BIT];

    assign i2c_stop_s  = wb_write &&
                         (wb_adr_i == WB_ADDR_CTRL) &&
                         wb_dat_i[CTRL_STOP_BIT];

    // TX FIFO yazma: TX_DATA adresine yazma
    assign tx_data_s   = wb_dat_i[7:0];
    assign tx_valid_s  = wb_write && (wb_adr_i == WB_ADDR_TX_DATA);

    // RX FIFO okuma: RX_DATA adresinden okuma
    assign rx_ready_s  = wb_read && (wb_adr_i == WB_ADDR_RX_DATA);

// =============================================================================
// REGISTER YAZMA LOJİĞİ (Senkron)
// =============================================================================

    always_ff @(posedge clk_i or negedge rst_ni) begin : reg_write
        if (!rst_ni) begin
            ctrl_reg_q    <= 8'h00;
            prescale_reg_q<= 8'd250;  // 250: 100 kHz default
            addr_reg_q    <= 7'h00;
            irq_mask_q    <= '0;
            irq_stat_q    <= '0;
            wb_ack_o      <= 1'b0;
            wb_err_o      <= 1'b0;
            wb_dat_o      <= 32'h0;
        end else begin
            // ── Varsayılan: Tek çevrimlik ACK/ERR sıfırla ──────────────────
            wb_ack_o <= 1'b0;
            wb_err_o <= 1'b0;

            // ── Self-clearing bitler ────────────────────────────────────────
            // START, STOP, FIFO_CLR yazma çevriminin hemen ertesinde 0 olur
            ctrl_reg_q[CTRL_START_BIT]    <= 1'b0;
            ctrl_reg_q[CTRL_STOP_BIT]     <= 1'b0;
            ctrl_reg_q[CTRL_FIFO_CLR_BIT] <= 1'b0;

            // ── IRQ STATUS güncelleme (set: olay olduğunda) ─────────────────
            // Olaylar her zaman OR'lanır (maske bağımsız)
            if (i2c_done)      irq_stat_q[IRQ_DONE_BIT]     <= 1'b1;
            if (i2c_ack_error) irq_stat_q[IRQ_ACK_ERR_BIT]  <= 1'b1;
            if (i2c_arb_lost)  irq_stat_q[IRQ_ARB_LOST_BIT] <= 1'b1;
            if (i2c_timeout)   irq_stat_q[IRQ_TIMEOUT_BIT]  <= 1'b1;
            if (i2c_tx_empty)  irq_stat_q[IRQ_TX_EMPTY_BIT] <= 1'b1;
            if (i2c_rx_full)   irq_stat_q[IRQ_RX_FULL_BIT]  <= 1'b1;

            // ── Wishbone İşlemi ─────────────────────────────────────────────
            if (wb_req) begin
                if (!wb_addr_ok) begin
                    // Geçersiz adres → hata yanıtı
                    wb_err_o <= 1'b1;
                end else begin
                    wb_ack_o <= 1'b1; // Başarılı transfer onayı

                    if (wb_write) begin
                        // ──── YAZMA ────────────────────────────────────────
                        case (wb_adr_i)

                            WB_ADDR_CTRL: begin
                                // Tüm bitleri yaz.
                                // START, STOP, FIFO_CLR: yukarıdaki self-clear
                                // bloğu ertesi çevrim sıfırlar; bu çevrim 1 kalır
                                // → i2c_start_s/stop_s kombinasyonel nabzı oluşur.
                                ctrl_reg_q <= wb_dat_i[7:0];
                            end

                            WB_ADDR_PRESCALE: begin
                                // Hız modu FAST değilse CPU prescale'i override edebilir
                                prescale_reg_q <= wb_dat_i[7:0];
                            end

                            WB_ADDR_TX_DATA: begin
                                // TX_DATA: FIFO'ya gidiyor (tx_valid_s zaten set)
                                // Burada ek kayıt gerekmez; FIFO doğrudan alıyor.
                                // Eğer FIFO doluysa tx_ready_s=0 → CPU polling yapmalı
                                // (Gelişmiş implementasyon: busy-wait veya IRQ kullan)
                            end

                            WB_ADDR_ADDR: begin
                                addr_reg_q <= wb_dat_i[6:0];
                            end

                            WB_ADDR_IRQ_MASK: begin
                                irq_mask_q <= wb_dat_i[IRQ_W-1:0];
                            end

                            WB_ADDR_IRQ_STAT: begin
                                // RW1C: 1 yazan bitler temizlenir
                                irq_stat_q <= irq_stat_q & ~wb_dat_i[IRQ_W-1:0];
                            end

                            // STATUS ve RX_DATA yazılmaz (RO/WO) — ack oluşur, etki yok
                            default: ; // Geçerli ama yazılamayan adres: sessizce yoksay

                        endcase

                    end else begin
                        // ──── OKUMA ────────────────────────────────────────
                        // wb_dat_o: kombinasyonel blokta atanabilir; burada
                        // kayıtlı varyant kullanılır (1 çevrim gecikme kabul)
                        wb_dat_o <= 32'h0; // Varsayılan: sıfır

                        case (wb_adr_i)

                            WB_ADDR_CTRL: begin
                                wb_dat_o <= {24'h0, ctrl_reg_q};
                            end

                            WB_ADDR_STATUS: begin
                                // Anlık durum — i2c_master çıkışlarından
                                wb_dat_o <= {23'h0,
                                    i2c_done,       // [8]
                                    i2c_rx_empty,   // [7]
                                    i2c_rx_full,    // [6]
                                    i2c_tx_empty,   // [5]
                                    i2c_tx_full,    // [4]
                                    i2c_timeout,    // [3]
                                    i2c_arb_lost,   // [2]
                                    i2c_ack_error,  // [1]
                                    i2c_busy        // [0]
                                };
                            end

                            WB_ADDR_PRESCALE: begin
                                wb_dat_o <= {24'h0, prescale_reg_q};
                            end

                            WB_ADDR_TX_DATA: begin
                                // TX_DATA write-only: okuma geçersiz (0 döner)
                                wb_dat_o <= 32'h0;
                            end

                            WB_ADDR_RX_DATA: begin
                                // RX FIFO'dan byte oku (rx_ready_s kombinasyonel 1 yaptı)
                                // rx_valid_o=0 ise stale veri okunabilir (CPU status kontrol etmeli)
                                wb_dat_o <= {24'h0, rx_data_s};
                            end

                            WB_ADDR_ADDR: begin
                                wb_dat_o <= {25'h0, addr_reg_q};
                            end

                            WB_ADDR_IRQ_MASK: begin
                                wb_dat_o <= {26'h0, irq_mask_q};
                            end

                            WB_ADDR_IRQ_STAT: begin
                                wb_dat_o <= {26'h0, irq_stat_q};
                            end

                            default: wb_dat_o <= 32'hDEAD_BEEF; // Erişilmez adres

                        endcase
                    end
                end
            end
        end
    end

// =============================================================================
// KESME (IRQ) LOJİĞİ
// =============================================================================
//
// irq_o = OR(IRQ_STATUS & IRQ_MASK) & ctrl_ie
// CPU IRQ_STATUS register'ını RW1C ile temizler (1 yazarak).
// ctrl_ie (CTRL[6]): Global kesme enable

    always_ff @(posedge clk_i or negedge rst_ni) begin : irq_logic
        if (!rst_ni) begin
            irq_o <= 1'b0;
        end else begin
            // Maskelenmiş kesme: herhangi bir aktif ve maskeli olay → irq
            irq_o <= ctrl_ie && |(irq_stat_q & irq_mask_q);
        end
    end

endmodule : i2c_wb_wrapper
