// =============================================================================
// Dosya    : i2c_wb_ssd1306_tb.sv
// Proje    : I2C Master IP — Wishbone B3
// Yazar    : Furkan Yıldırım
// Açıklama : i2c_wb_wrapper (B3) üzerinden SSD1306 OLED simülasyonu.
//
//  DUT      : i2c_wb_wrapper
//  I2C Slave: SSD1306 modeli — adres 0x3C (SA0=0)
//
//  Test Senaryoları:
//    TEST 1 : Display OFF komutu        [0x00][0xAE]
//    TEST 2 : Kontrast ayarı            [0x00][0x81][0x7F]
//    TEST 3 : Kısmi init dizisi         [0x00] + 10 komut byte
//    TEST 4 : Piksel verisi (data mode) [0x40][0xFF][0xAA][0x55][0x00]
//    TEST 5 : Yanlış adres (0x3D)       → NACK / ACK hatası beklenir
//    TEST 6 : Display ON + IRQ tabanlı tamamlama
//
//  Çalıştırmak için Makefile'da değiştir:
//    TB_SRC       := ./tb/i2c_wb_ssd1306_tb.sv
//    --top-module   i2c_wb_ssd1306_tb
// =============================================================================

`timescale 1ns/1ps

import i2c_ip_pkg::*;

module i2c_wb_ssd1306_tb;

    // =========================================================================
    // Parametreler
    // =========================================================================
    localparam int CLK_PERIOD_NS = 20;           // 50 MHz sistem saati
    localparam int PRESCALE_SIM  = 10;           // SCL yarım-periyot (cycle sayısı)
    localparam int GLITCH_FILTER = 3;

    localparam logic [6:0] SSD1306_ADDR = 7'h3C; // SA0=0

    // SSD1306 Kontrol Byte Sabitleri
    localparam logic [7:0] CTRL_CMD  = 8'h00;    // Co=0, D/C=0: komut akışı
    localparam logic [7:0] CTRL_DATA = 8'h40;    // Co=0, D/C=1: veri akışı

    // SSD1306 Komut Sabitleri
    localparam logic [7:0] SSD_DISPLAY_OFF  = 8'hAE;
    localparam logic [7:0] SSD_DISPLAY_ON   = 8'hAF;
    localparam logic [7:0] SSD_SET_CONTRAST = 8'h81;
    localparam logic [7:0] SSD_MUX_RATIO    = 8'hA8;
    localparam logic [7:0] SSD_DISP_OFFSET  = 8'hD3;
    localparam logic [7:0] SSD_CLK_DIV      = 8'hD5;
    localparam logic [7:0] SSD_COM_PINS     = 8'hDA;
    localparam logic [7:0] SSD_CHARGE_PUMP  = 8'h8D;
    localparam logic [7:0] SSD_NORMAL_DISP  = 8'hA6;
    localparam logic [7:0] SSD_SEG_REMAP    = 8'hA1;

    // =========================================================================
    // Sinyal Tanımları
    // =========================================================================
    logic clk   = 0;
    logic rst_n = 0;

    // Wishbone B3 Master sinyalleri
    logic [31:0] wb_dat_i = 0;
    logic [31:0] wb_dat_o;
    logic [7:0]  wb_adr_i = 0;
    logic        wb_we_i  = 0;
    logic        wb_stb_i = 0;
    logic        wb_cyc_i = 0;
    logic [3:0]  wb_sel_i = 4'b1111;
    logic        wb_ack_o;
    logic        wb_err_o;
    logic        irq_o;

    // I2C Open-Drain Bus Modeli
    // scl_oe/sda_oe: 1=Hi-Z(HIGH), 0=LOW sür
    logic scl_oe, sda_oe;
    logic scl_bus, sda_bus;
    logic slave_sda_pull = 0; // Slave SDA'yı LOW çekiyor (ACK veya read data)

    // Wired-AND: HIGH sadece kimse LOW sürmüyorsa
    assign scl_bus = scl_oe;
    assign sda_bus = sda_oe & ~slave_sda_pull;

    // =========================================================================
    // Saat Üretimi
    // =========================================================================
    always #(CLK_PERIOD_NS/2) clk <= ~clk;

    // =========================================================================
    // DUT — i2c_wb_wrapper (Wishbone B3)
    // =========================================================================
    i2c_wb_wrapper #(
        .SYS_CLK_HZ    (50_000_000),
        .TX_FIFO_DEPTH (16),
        .RX_FIFO_DEPTH (16)
    ) u_dut (
        .clk_i    (clk),
        .rst_ni   (rst_n),
        .wb_dat_i (wb_dat_i),
        .wb_adr_i (wb_adr_i),
        .wb_we_i  (wb_we_i),
        .wb_stb_i (wb_stb_i),
        .wb_cyc_i (wb_cyc_i),
        .wb_sel_i (wb_sel_i),
        .wb_dat_o (wb_dat_o),
        .wb_ack_o (wb_ack_o),
        .wb_err_o (wb_err_o),
        .irq_o    (irq_o),
        .scl_in_i (scl_bus),
        .sda_in_i (sda_bus),
        .scl_oe_o (scl_oe),
        .sda_oe_o (sda_oe)
    );

    // =========================================================================
    // SSD1306 I2C Slave Modeli
    // =========================================================================
    //
    // Protokol:
    //   [START][0x78 (0x3C<<1|W)][ACK][CTRL_BYTE][ACK][DATA...][ACK...][STOP]
    //   CTRL_BYTE[6]=0 → CMD modu, =1 → DATA modu
    //
    // Slave her byte'a ACK verir. Alınan byte'lar sl_log[] dizisine kaydedilir.
    // ACK zamanlaması: bit_cnt=8'de (8 SCL yükselen kenardan sonra) SCL düşerken.
    // Log zamanlaması: aynı anda — sl_shift o noktada tam byte'ı içerir.

    // ── Glitch Filtresi ───────────────────────────────────────────────────────
    logic [GLITCH_FILTER:0] scl_pipe, sda_pipe;
    logic scl_f, sda_f, scl_f_prev, sda_f_prev;
    logic sf_scl_rise, sf_scl_fall, sf_start, sf_stop;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            scl_pipe   <= '1; sda_pipe   <= '1;
            scl_f      <= 1'b1; sda_f      <= 1'b1;
            scl_f_prev <= 1'b1; sda_f_prev <= 1'b1;
        end else begin
            scl_pipe   <= {scl_pipe[GLITCH_FILTER-1:0], scl_bus};
            sda_pipe   <= {sda_pipe[GLITCH_FILTER-1:0], sda_bus};
            scl_f_prev <= scl_f;
            sda_f_prev <= sda_f;
            if (&scl_pipe[GLITCH_FILTER:0])  scl_f <= 1'b1;
            if (~|scl_pipe[GLITCH_FILTER:0]) scl_f <= 1'b0;
            if (&sda_pipe[GLITCH_FILTER:0])  sda_f <= 1'b1;
            if (~|sda_pipe[GLITCH_FILTER:0]) sda_f <= 1'b0;
        end
    end

    assign sf_scl_rise = scl_f  & ~scl_f_prev;
    assign sf_scl_fall = ~scl_f &  scl_f_prev;
    assign sf_start    = scl_f  &  sda_f_prev & ~sda_f; // SDA↓ while SCL HIGH
    assign sf_stop     = scl_f  & ~sda_f_prev &  sda_f; // SDA↑ while SCL HIGH

    // ── Slave Durum Değişkenleri ──────────────────────────────────────────────
    logic [3:0] sl_bit_cnt;
    logic       sl_active;
    logic [7:0] sl_shift;
    logic       sl_addr_phase; // Adres byte bekleniyor
    logic       sl_ctrl_phase; // Kontrol byte bekleniyor
    logic       sl_matched;    // Adres eşleşti
    logic       sl_data_mode;  // 0=CMD, 1=DATA (CTRL_BYTE[6]'dan)

    // Alınan byte log (circular, 64 slot)
    logic [7:0] sl_log         [0:63];
    logic       sl_log_is_data [0:63]; // 1=data, 0=cmd
    int         sl_log_cnt  = 0;
    int         sl_cmd_cnt  = 0;
    int         sl_data_cnt = 0;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            sl_bit_cnt     <= '0;
            sl_active      <= 1'b0;
            sl_shift       <= '0;
            sl_addr_phase  <= 1'b1;
            sl_ctrl_phase  <= 1'b0;
            sl_matched     <= 1'b0;
            sl_data_mode   <= 1'b0;
            slave_sda_pull <= 1'b0;
        end else begin

            // ── START ──────────────────────────────────────────────────────
            if (sf_start) begin
                sl_active      <= 1'b1;
                sl_bit_cnt     <= '0;
                sl_shift       <= '0;
                sl_addr_phase  <= 1'b1;
                sl_ctrl_phase  <= 1'b0;
                sl_matched     <= 1'b0;
                sl_data_mode   <= 1'b0;
                slave_sda_pull <= 1'b0;
            end

            // ── STOP ───────────────────────────────────────────────────────
            if (sf_stop && sl_active) begin
                sl_active      <= 1'b0;
                slave_sda_pull <= 1'b0;
                sl_bit_cnt     <= '0;
            end

            // ── Aktif İletişim ─────────────────────────────────────────────
            if (sl_active && !sf_start && !sf_stop) begin

                // SCL Rising → Bit örnekle, sayacı ilerlet
                if (sf_scl_rise) begin
                    sl_shift   <= {sl_shift[6:0], sda_bus};
                    sl_bit_cnt <= sl_bit_cnt + 4'd1;
                end

                // SCL Falling → ACK sür veya faz geçişi yap
                if (sf_scl_fall) begin

                    // ── Adres Fazı ─────────────────────────────────────────
                    if (sl_addr_phase) begin
                        if (sl_bit_cnt == 4'd8) begin
                            // sl_shift = {addr[6:0], R/W}  (8 rising kenar sonrası)
                            if (sl_shift[7:1] == SSD1306_ADDR && sl_shift[0] == 1'b0) begin
                                slave_sda_pull <= 1'b1; // ACK
                                sl_matched     <= 1'b1;
                                $display("[%0t] [SSD1306] Adres ACK: 0x%02h (WRITE)",
                                         $time, sl_shift[7:1]);
                            end else begin
                                slave_sda_pull <= 1'b0; // NACK
                                sl_matched     <= 1'b0;
                                $display("[%0t] [SSD1306] Adres NACK: 0x%02h ≠ 0x%02h",
                                         $time, sl_shift[7:1], SSD1306_ADDR);
                            end
                        end else if (sl_bit_cnt >= 4'd9) begin
                            slave_sda_pull <= 1'b0;
                            sl_addr_phase  <= 1'b0;
                            sl_ctrl_phase  <= 1'b1;
                            sl_bit_cnt     <= '0;
                            sl_shift       <= '0;
                        end else begin
                            slave_sda_pull <= 1'b0;
                        end

                    // ── Kontrol Byte Fazı ──────────────────────────────────
                    end else if (sl_ctrl_phase && sl_matched) begin
                        if (sl_bit_cnt == 4'd8) begin
                            // bit[6] = D/C#: 0=CMD, 1=DATA
                            sl_data_mode   <= sl_shift[6];
                            slave_sda_pull <= 1'b1; // ACK
                            $display("[%0t] [SSD1306] Kontrol byte: 0x%02h → mod: %s",
                                     $time, sl_shift,
                                     sl_shift[6] ? "DATA" : "CMD");
                        end else if (sl_bit_cnt >= 4'd9) begin
                            slave_sda_pull <= 1'b0;
                            sl_ctrl_phase  <= 1'b0;
                            sl_bit_cnt     <= '0;
                            sl_shift       <= '0;
                        end else begin
                            slave_sda_pull <= 1'b0;
                        end

                    // ── Veri / Komut Byte Fazı ─────────────────────────────
                    end else if (!sl_addr_phase && !sl_ctrl_phase && sl_matched) begin
                        if (sl_bit_cnt == 4'd8) begin
                            // sl_shift = alınan byte (tam, 9. shift'ten önce)
                            slave_sda_pull <= 1'b1; // ACK
                            // Byte'ı log'a kaydet (bit_cnt=8 anı: sl_shift doğru)
                            sl_log        [sl_log_cnt % 64] <= sl_shift;
                            sl_log_is_data[sl_log_cnt % 64] <= sl_data_mode;
                            sl_log_cnt  <= sl_log_cnt + 1;
                            if (sl_data_mode) sl_data_cnt <= sl_data_cnt + 1;
                            else              sl_cmd_cnt  <= sl_cmd_cnt  + 1;
                            if (sl_data_mode)
                                $display("[%0t] [SSD1306] DATA byte: 0x%02h",
                                         $time, sl_shift);
                            else
                                $display("[%0t] [SSD1306] CMD  byte: 0x%02h",
                                         $time, sl_shift);
                        end else if (sl_bit_cnt >= 4'd9) begin
                            slave_sda_pull <= 1'b0;
                            sl_bit_cnt     <= '0;
                            sl_shift       <= '0;
                        end else begin
                            slave_sda_pull <= 1'b0;
                        end

                    end else begin
                        slave_sda_pull <= 1'b0;
                    end
                end
            end
        end
    end

    // Bus olay logları
    always_ff @(posedge clk) begin
        if (sf_start) $display("[%0t] [BUS] ─── START ───", $time);
        if (sf_stop)  $display("[%0t] [BUS] ─── STOP  ───", $time);
    end

    // =========================================================================
    // Wishbone B3 Yardımcı Task'lar
    // =========================================================================
    //
    // B3 Classic el sıkışması:
    //   Cycle 1: Master sinyalleri sürer
    //   Cycle 2 (posedge): DUT örnekler → wb_ack_o NBA ile 1 olur
    //   Cycle 2 sonrası : Master STB'yi bırakır
    //   Cycle 3 (posedge): DUT wb_ack_o'yu tekrar 0'a çeker

    task automatic wb_write(input logic [7:0] addr, input logic [31:0] data);
        @(posedge clk);         // Saat kenarına hizalan
        wb_adr_i = addr;        // Sinyalleri sür (sonraki posedge için)
        wb_dat_i = data;
        wb_we_i  = 1'b1;
        wb_sel_i = 4'b1111;
        wb_stb_i = 1'b1;
        wb_cyc_i = 1'b1;
        @(posedge clk);         // DUT bu kenarı örnekler; ACK=1 (NBA)
        wb_stb_i = 1'b0;        // B3: ACK görüldü → STB bırak
        wb_cyc_i = 1'b0;
        wb_we_i  = 1'b0;
        @(posedge clk);         // Bus release — DUT ACK'ı temizler
    endtask

    task automatic wb_read(input logic [7:0] addr, output logic [31:0] data);
        @(posedge clk);
        wb_adr_i = addr;
        wb_we_i  = 1'b0;
        wb_sel_i = 4'b1111;
        wb_stb_i = 1'b1;
        wb_cyc_i = 1'b1;
        @(posedge clk);         // DUT örnekler; wb_dat_o ve ACK=1 (NBA)
        data     = wb_dat_o;    // Kayıtlı çıkış: ACK ile birlikte geçerli
        wb_stb_i = 1'b0;
        wb_cyc_i = 1'b0;
        @(posedge clk);
    endtask

    // STATUS[BUSY] sıfırlanana kadar Wishbone üzerinden poll et
    task automatic poll_not_busy(input int max_polls = 50000);
        logic [31:0] status;
        int cnt = 0;
        do begin
            wb_read(WB_ADDR_STATUS, status);
            cnt++;
        end while (status[STAT_BUSY_BIT] && cnt < max_polls);
        if (cnt >= max_polls)
            $display("[%0t] [WARN] poll_not_busy: timeout!", $time);
    endtask

    // IRQ_STATUS'u oku ve RW1C ile temizle
    task automatic read_clear_irq(output logic [31:0] irq_stat);
        wb_read(WB_ADDR_IRQ_STAT, irq_stat);
        wb_write(WB_ADDR_IRQ_STAT, irq_stat); // 1 yaz → temizle
    endtask

    // =========================================================================
    // SSD1306 Yardımcı Task'lar
    // =========================================================================

    // TX FIFO'ya tek byte push et
    task automatic tx_push(input logic [7:0] data);
        wb_write(WB_ADDR_TX_DATA, {24'h0, data});
    endtask

    // =========================================================================
    // Test Yardımcıları
    // =========================================================================
    int test_pass = 0;
    int test_fail = 0;

    task automatic check(input string name, input logic cond);
        if (cond) begin
            $display("[%0t]   PASS: %s", $time, name);
            test_pass++;
        end else begin
            $display("[%0t]   FAIL: %s", $time, name);
            test_fail++;
        end
    endtask

    // =========================================================================
    // Ana Test Akışı
    // =========================================================================
    initial begin
        $display("=========================================================");
        $display("  I2C Wishbone B3 — SSD1306 OLED Simülasyonu");
        $display("=========================================================");

        if ($test$plusargs("trace")) begin
            $dumpfile("sim/vcd/ssd1306_trace.vcd");
            $dumpvars(0, i2c_wb_ssd1306_tb);
        end

        // ── Reset ─────────────────────────────────────────────────────────
        #100;
        rst_n = 1;
        repeat(20) @(posedge clk);

        // ── PRESCALE: Simülasyon için hızlandır ───────────────────────────
        // Varsayılan 250 (100 kHz @ 50 MHz) → 10 (2.5 MHz sim hızı)
        wb_write(WB_ADDR_PRESCALE, 32'(PRESCALE_SIM));
        repeat(5) @(posedge clk);

        // ── Core'u Etkinleştir ────────────────────────────────────────────
        // CTRL'ye EN=1 yaz. Neden ayrı: pending_regs bloğu start_pend_q'yu
        // sadece en_i=1 iken set eder. en_i = ctrl_reg_q[0] (kayıtlı değer).
        // EN ve START aynı çevrimde yazılırsa, kayıtlı ctrl_reg_q henüz 0 olduğu
        // için en_i=0 → start_pend_q set edilmez. EN'i önceden yazarak
        // kayıtlı değeri 1'e çekiyoruz; sonraki START yazmaları doğru çalışır.
        wb_write(WB_ADDR_CTRL, 32'h01);  // EN=1
        repeat(2) @(posedge clk);

        // ═════════════════════════════════════════════════════════════════
        // TEST 1: Display OFF — tek komut [0x00][0xAE]
        // ═════════════════════════════════════════════════════════════════
        begin : test1
            logic [31:0] status;
            int log_before;
            int cmd_before;

            $display("\n--- TEST 1: Display OFF [0x00][0xAE] ---");
            log_before = sl_log_cnt;
            cmd_before = sl_cmd_cnt;

            tx_push(CTRL_CMD);
            tx_push(SSD_DISPLAY_OFF);   // 0xAE

            wb_write(WB_ADDR_ADDR, {25'h0, SSD1306_ADDR}); // Slave adres = 0x3C
            wb_write(WB_ADDR_CTRL, 32'h03);                 // EN=1, START=1, RD_NWR=0

            poll_not_busy();
            wb_read(WB_ADDR_STATUS, status);

            check("ACK hatasi yok",
                  status[STAT_ACK_ERR_BIT] == 1'b0);
            check("1 komut byte alindi",
                  (sl_log_cnt - log_before) == 1);
            if (sl_log_cnt > log_before)
                check("Komut degeri = 0xAE",
                      sl_log[log_before % 64] == SSD_DISPLAY_OFF);

            repeat(50) @(posedge clk);
            $display("--- TEST 1 BITTI ---");
        end

        // ═════════════════════════════════════════════════════════════════
        // TEST 2: Kontrast Ayarı [0x00][0x81][0x7F]
        // ═════════════════════════════════════════════════════════════════
        begin : test2
            logic [31:0] status;
            int log_before;

            $display("\n--- TEST 2: Kontrast [0x00][0x81][0x7F] ---");
            log_before = sl_log_cnt;

            tx_push(CTRL_CMD);
            tx_push(SSD_SET_CONTRAST);  // 0x81
            tx_push(8'h7F);             // Kontrast değeri

            // WB_ADDR_ADDR hâlâ 0x3C (TEST 1'den kaldı)
            wb_write(WB_ADDR_CTRL, 32'h03);

            poll_not_busy();
            wb_read(WB_ADDR_STATUS, status);

            check("ACK hatasi yok",
                  status[STAT_ACK_ERR_BIT] == 1'b0);
            check("2 komut byte alindi",
                  (sl_log_cnt - log_before) == 2);
            if (sl_log_cnt >= log_before + 2) begin
                check("1. byte: SET_CONTRAST (0x81)",
                      sl_log[log_before % 64] == SSD_SET_CONTRAST);
                check("2. byte: kontrast degeri (0x7F)",
                      sl_log[(log_before + 1) % 64] == 8'h7F);
            end

            repeat(50) @(posedge clk);
            $display("--- TEST 2 BITTI ---");
        end

        // ═════════════════════════════════════════════════════════════════
        // TEST 3: Kısmi Init Dizisi — tek FIFO yükünde 10 komut byte
        //   [0x00][0xA8][0x3F][0xD3][0x00][0xD5][0x80][0xDA][0x12][0x8D][0x14]
        //    CTRL  MUX   63   OFFS  0    CLK   0x80  COM  0x12 PUMP  ON
        // ═════════════════════════════════════════════════════════════════
        begin : test3
            logic [31:0] status;
            int log_before;
            int bytes_rcvd;

            $display("\n--- TEST 3: Kismi Init (10 komut byte) ---");
            log_before = sl_log_cnt;

            tx_push(CTRL_CMD);
            tx_push(SSD_MUX_RATIO);    // 0xA8
            tx_push(8'h3F);            // 64 satır
            tx_push(SSD_DISP_OFFSET);  // 0xD3
            tx_push(8'h00);            // Offset = 0
            tx_push(SSD_CLK_DIV);      // 0xD5
            tx_push(8'h80);            // Varsayzılan frekans
            tx_push(SSD_COM_PINS);     // 0xDA
            tx_push(8'h12);            // 128×64 konfigürasyon
            tx_push(SSD_CHARGE_PUMP);  // 0x8D
            tx_push(8'h14);            // Charge pump aktif

            wb_write(WB_ADDR_CTRL, 32'h03);

            poll_not_busy();
            wb_read(WB_ADDR_STATUS, status);

            bytes_rcvd = sl_log_cnt - log_before;
            $display("[%0t] [TB] Alinan komut byte sayisi: %0d", $time, bytes_rcvd);

            check("ACK hatasi yok",
                  status[STAT_ACK_ERR_BIT] == 1'b0);
            check("10 komut byte alindi", bytes_rcvd == 10);

            if (bytes_rcvd >= 10) begin
                check("MUX_RATIO komutu (0xA8)",
                      sl_log[log_before % 64] == SSD_MUX_RATIO);
                check("MUX deger = 0x3F",
                      sl_log[(log_before + 1) % 64] == 8'h3F);
                check("CHARGE_PUMP komutu (0x8D)",
                      sl_log[(log_before + 8) % 64] == SSD_CHARGE_PUMP);
                check("CHARGE_PUMP aktif (0x14)",
                      sl_log[(log_before + 9) % 64] == 8'h14);
            end

            repeat(50) @(posedge clk);
            $display("--- TEST 3 BITTI ---");
        end

        // ═════════════════════════════════════════════════════════════════
        // TEST 4: Piksel Verisi — Data Modu [0x40][0xFF][0xAA][0x55][0x00]
        // ═════════════════════════════════════════════════════════════════
        begin : test4
            logic [31:0] status;
            int log_before;
            int data_before;

            $display("\n--- TEST 4: Piksel Verisi [0x40][0xFF][0xAA][0x55][0x00] ---");
            log_before  = sl_log_cnt;
            data_before = sl_data_cnt;

            tx_push(CTRL_DATA);  // 0x40 — veri modu
            tx_push(8'hFF);
            tx_push(8'hAA);
            tx_push(8'h55);
            tx_push(8'h00);

            wb_write(WB_ADDR_CTRL, 32'h03);

            poll_not_busy();
            wb_read(WB_ADDR_STATUS, status);

            check("ACK hatasi yok",
                  status[STAT_ACK_ERR_BIT] == 1'b0);
            check("4 data byte alindi",
                  (sl_data_cnt - data_before) == 4);
            if ((sl_data_cnt - data_before) >= 4) begin
                check("1. data byte = 0xFF",
                      sl_log[log_before % 64] == 8'hFF);
                check("4. data byte = 0x00",
                      sl_log[(log_before + 3) % 64] == 8'h00);
                check("Tum data byte'lar data modunda",
                      sl_log_is_data[log_before % 64] == 1'b1);
            end

            repeat(50) @(posedge clk);
            $display("--- TEST 4 BITTI ---");
        end

        // ═════════════════════════════════════════════════════════════════
        // TEST 5: Yanlış Adres (0x3D ≠ 0x3C) → NACK / ACK Hatası
        // ═════════════════════════════════════════════════════════════════
        begin : test5
            logic [31:0] status;

            $display("\n--- TEST 5: Yanlis Adres (0x3D) -> NACK ---");

            tx_push(CTRL_CMD);
            tx_push(SSD_DISPLAY_ON);

            wb_write(WB_ADDR_ADDR, 32'h3D);  // Yanlış adres
            wb_write(WB_ADDR_CTRL, 32'h03);

            poll_not_busy();
            wb_read(WB_ADDR_STATUS, status);

            check("ACK hatasi VAR (beklenen NACK)",
                  status[STAT_ACK_ERR_BIT] == 1'b1);
            check("Arbitrasyon kaybi yok",
                  status[STAT_ARB_LOST_BIT] == 1'b0);

            // TX FIFO temizle, sonraki test için hazırla
            wb_write(WB_ADDR_CTRL, 32'h81); // EN=1, FIFO_CLR=1
            repeat(5) @(posedge clk);

            repeat(50) @(posedge clk);
            $display("--- TEST 5 BITTI ---");
        end

        // ═════════════════════════════════════════════════════════════════
        // TEST 6: Display ON + IRQ Tabanlı Tamamlama
        //   IRQ_MASK[DONE]=1, CTRL[IE]=1 ayarlanır.
        //   İşlem tamamlandığında irq_o=1 beklenir.
        //   IRQ_STATUS[DONE] okunur ve RW1C ile temizlenir.
        // ═════════════════════════════════════════════════════════════════
        begin : test6
            logic [31:0] irq_stat;
            logic [31:0] status;
            int log_before;
            int irq_wait;

            $display("\n--- TEST 6: Display ON + IRQ Tamamlama ---");
            log_before = sl_log_cnt;

            // IRQ_MASK: DONE biti aç; CTRL: IE=1
            wb_write(WB_ADDR_IRQ_MASK, 32'h01); // IRQ_MASK[DONE]=1
            wb_write(WB_ADDR_IRQ_STAT, 32'hFF); // Bekleyen IRQ'ları temizle
            wb_write(WB_ADDR_CTRL, 32'h41);     // EN=1, IE=1 (START yok)

            // Doğru adresi yeniden set et (TEST 5'te 0x3D yazıldı)
            wb_write(WB_ADDR_ADDR, {25'h0, SSD1306_ADDR});

            tx_push(CTRL_CMD);
            tx_push(SSD_DISPLAY_ON);   // 0xAF

            // START: EN=1, START=1, IE=1
            wb_write(WB_ADDR_CTRL, 32'h43);

            // irq_o sinyalini doğrudan izle (max 5000 cycle)
            irq_wait = 0;
            while (!irq_o && irq_wait < 5000) begin
                @(posedge clk);
                irq_wait++;
            end
            $display("[%0t] [TB] IRQ bekleme dongusu: %0d cycle", $time, irq_wait);

            check("IRQ tetiklendi (irq_o=1)", irq_o == 1'b1);

            read_clear_irq(irq_stat);
            $display("[%0t] [TB] IRQ_STATUS = 0x%08h", $time, irq_stat);
            check("IRQ_STATUS[DONE] seti", irq_stat[IRQ_DONE_BIT] == 1'b1);

            poll_not_busy();
            wb_read(WB_ADDR_STATUS, status);
            check("ACK hatasi yok", status[STAT_ACK_ERR_BIT] == 1'b0);

            // Son alınan byte Display ON (0xAF) olmalı
            if (sl_log_cnt > log_before)
                check("Display ON komutu (0xAF) alindi",
                      sl_log[(sl_log_cnt - 1) % 64] == SSD_DISPLAY_ON);
            else
                check("Display ON komutu alindi", 1'b0);

            // IRQ ve IE'yi kapat
            wb_write(WB_ADDR_IRQ_MASK, 32'h00);
            wb_write(WB_ADDR_CTRL,     32'h01); // IE=0, EN=1

            repeat(50) @(posedge clk);
            $display("--- TEST 6 BITTI ---");
        end

        // ═════════════════════════════════════════════════════════════════
        // SONUÇ RAPORU
        // ═════════════════════════════════════════════════════════════════
        $display("\n=========================================================");
        $display("  SSD1306 Slave Istatistikleri:");
        $display("    Toplam komut byte  : %0d", sl_cmd_cnt);
        $display("    Toplam veri byte   : %0d", sl_data_cnt);
        $display("=========================================================");
        $display("  TEST SONUCLARI:");
        $display("    PASS : %0d", test_pass);
        $display("    FAIL : %0d", test_fail);
        if (test_fail == 0)
            $display("  TUM TESTLER BASARILI");
        else
            $display("  BAZI TESTLER BASARISIZ");
        $display("=========================================================");

        #500;
        $finish;
    end

    // Güvenlik timeout: 100 ms simülasyon süresi
    initial begin
        #100_000_000;
        $display("[TB] 100ms SIMULASYON TIMEOUT!");
        $finish;
    end

endmodule : i2c_wb_ssd1306_tb
