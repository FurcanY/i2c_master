`timescale 1ns/1ps
// =============================================================================
// Dosya    : i2c_ip_tb.sv
// Proje    : I2C Master IP
// Yazar    : Furkan Yıldırım
// Açıklama : I2C Master çekirdeğinin protokol-seviyesinde doğrulaması.
//
//  i2c_master modülünü DOĞRUDAN instantiate eder ve I2C bus üzerindeki
//  SCL/SDA sinyallerini izleyerek protokol doğruluğunu test eder.
//
//  Testler:
//    TEST 1: I2C Write — 1 byte (slave ACK)
//    TEST 2: I2C Write — yanlış adres → slave NACK
//    TEST 3: I2C Read  — 1 byte slave'den okuma
//    TEST 4: I2C Write — 2 byte arka arkaya
// =============================================================================

import i2c_ip_pkg::*;

module i2c_ip_tb;

    // =========================================================================
    // Parametreler
    // =========================================================================
    localparam int CLK_PERIOD_NS = 20;  // 50 MHz
    localparam int PRESCALE_VAL  = 10;  // Hızlı sim: SCL ~ 2.5 MHz
    // Glitch filter: Bu kadar cycle stabil kalırsa geçerli kenar
    localparam int GLITCH_FILTER = 3;

    // =========================================================================
    // DUT Sinyalleri
    // =========================================================================
    logic        clk   = 0;
    logic        rst_n = 0;

    logic [7:0]  prescale;
    logic        en, start_cmd, stop_cmd, read_nwrite, ack_ctrl;
    logic [6:0]  addr;
    logic        fifo_clr;

    logic [7:0]  tx_data;
    logic        tx_valid, tx_ready;
    logic [7:0]  rx_data;
    logic        rx_valid, rx_ready;

    logic        busy, done, ack_error, arb_lost, timeout_flag;
    logic        tx_full, tx_empty, rx_full, rx_empty;

    logic        scl_oe, sda_oe;
    logic        scl_bus, sda_bus;
    logic        slave_sda_drive;

    // Open-drain wired-AND bus modeli
    assign scl_bus = scl_oe;   // slave SCL çekmiyor
    assign sda_bus = sda_oe & ~slave_sda_drive;

    // =========================================================================
    // Saat Üretimi
    // =========================================================================
    always #(CLK_PERIOD_NS/2) clk <= ~clk;

    // =========================================================================
    // DUT
    // =========================================================================
    i2c_master #(
        .SYS_CLK_HZ    (50_000_000),
        .TX_FIFO_DEPTH  (16),
        .RX_FIFO_DEPTH  (16)
    ) u_dut (
        .clk_i          (clk),
        .rst_ni         (rst_n),
        .prescale_i     (prescale),
        .en_i           (en),
        .start_i        (start_cmd),
        .stop_i         (stop_cmd),
        .read_nwrite_i  (read_nwrite),
        .ack_ctrl_i     (ack_ctrl),
        .addr_i         (addr),
        .fifo_clr_i     (fifo_clr),
        .tx_data_i      (tx_data),
        .tx_valid_i     (tx_valid),
        .tx_ready_o     (tx_ready),
        .rx_data_o      (rx_data),
        .rx_valid_o     (rx_valid),
        .rx_ready_i     (rx_ready),
        .busy_o         (busy),
        .done_o         (done),
        .ack_error_o    (ack_error),
        .arb_lost_o     (arb_lost),
        .timeout_o      (timeout_flag),
        .tx_full_o      (tx_full),
        .tx_empty_o     (tx_empty),
        .rx_full_o      (rx_full),
        .rx_empty_o     (rx_empty),
        .scl_in_i       (scl_bus),
        .sda_in_i       (sda_bus),
        .scl_oe_o       (scl_oe),
        .sda_oe_o       (sda_oe)
    );

    // =========================================================================
    // I2C Slave Modeli — Glitch-resistant, akıllı slave
    // =========================================================================
    //
    // Özellikler:
    //   - Glitch filtreli SCL/SDA kenar algılama
    //   - Adres eşleştirme (programlanabilir)
    //   - Write: byte alır, loglar, ACK verir
    //   - Read: programlanabilir byte gönderir
    //   - NACK: yanlış adres veya zorla NACK

    logic [6:0] slave_addr_cfg   = 7'h50;
    logic [7:0] slave_tx_data    = 8'hBE;
    logic       slave_nack_force = 1'b0;

    // Filtrelenmiş sinyal kaydı
    logic [GLITCH_FILTER:0] scl_pipe, sda_pipe;
    logic       scl_f, sda_f;              // Filtrelenmiş stabil değerler
    logic       scl_f_prev, sda_f_prev;    // Önceki stabil değerler
    logic       sf_scl_rise, sf_scl_fall;
    logic       sf_start, sf_stop;

    // Glitch filter: sinyal GLITCH_FILTER cycle stabil kalınca güncelle
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            scl_pipe <= '1;
            sda_pipe <= '1;
            scl_f    <= 1'b1;
            sda_f    <= 1'b1;
            scl_f_prev <= 1'b1;
            sda_f_prev <= 1'b1;
        end else begin
            scl_pipe <= {scl_pipe[GLITCH_FILTER-1:0], scl_bus};
            sda_pipe <= {sda_pipe[GLITCH_FILTER-1:0], sda_bus};

            scl_f_prev <= scl_f;
            sda_f_prev <= sda_f;

            // SCL stabil HIGH kontrolü
            if (&scl_pipe[GLITCH_FILTER:0])  scl_f <= 1'b1;
            if (~|scl_pipe[GLITCH_FILTER:0]) scl_f <= 1'b0;

            // SDA stabil kontrol
            if (&sda_pipe[GLITCH_FILTER:0])  sda_f <= 1'b1;
            if (~|sda_pipe[GLITCH_FILTER:0]) sda_f <= 1'b0;
        end
    end

    assign sf_scl_rise = scl_f & ~scl_f_prev;
    assign sf_scl_fall = ~scl_f & scl_f_prev;
    assign sf_start    = scl_f & sda_f_prev & ~sda_f;   // SDA ↓ while SCL stable HIGH
    assign sf_stop     = scl_f & ~sda_f_prev & sda_f;   // SDA ↑ while SCL stable HIGH

    // Slave durum makinesi
    logic [3:0] sl_bit_cnt;
    logic       sl_active;
    logic [7:0] sl_shift_rx;
    logic       sl_addr_phase;
    logic       sl_matched;
    logic       sl_rw_bit;
    logic       sl_in_read;
    logic [7:0] sl_shift_tx;

    // Alınan byte'lar (doğrulama için)
    logic [7:0] sl_received_bytes [0:15];
    int         sl_rx_count = 0;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            sl_bit_cnt      <= '0;
            sl_active       <= 1'b0;
            sl_shift_rx     <= '0;
            sl_addr_phase   <= 1'b1;
            sl_matched      <= 1'b0;
            sl_rw_bit       <= 1'b0;
            sl_in_read      <= 1'b0;
            sl_shift_tx     <= '0;
            slave_sda_drive <= 1'b0;
        end else begin

            // ── START ─────────────────────────────────────────────────────
            if (sf_start) begin
                sl_active       <= 1'b1;
                sl_bit_cnt      <= 4'd0;
                sl_shift_rx     <= '0;
                sl_addr_phase   <= 1'b1;
                sl_matched      <= 1'b0;
                sl_in_read      <= 1'b0;
                slave_sda_drive <= 1'b0;
                $display("[%0t] [SLAVE] ─── START ───", $time);
            end

            // ── STOP ──────────────────────────────────────────────────────
            if (sf_stop && sl_active) begin
                sl_active       <= 1'b0;
                sl_bit_cnt      <= '0;
                slave_sda_drive <= 1'b0;
                $display("[%0t] [SLAVE] ─── STOP ───", $time);
            end

            // ── Aktif iletişim ────────────────────────────────────────────
            if (sl_active && !sf_start && !sf_stop) begin

                // ── SCL Rising: Veri örnekle ──────────────────────────────
                if (sf_scl_rise) begin
                    if (!sl_in_read || sl_addr_phase) begin
                        // Write/adres: SDA'dan bit oku
                        sl_shift_rx <= {sl_shift_rx[6:0], sda_bus};
                        sl_bit_cnt  <= sl_bit_cnt + 4'd1;
                    end else begin
                        // Read: master ACK/NACK (9. bit)
                        if (sl_bit_cnt == 4'd8) begin
                            if (sda_bus == 1'b0) begin
                                $display("[%0t] [SLAVE] Master ACK → devam", $time);
                                sl_shift_tx <= slave_tx_data;
                            end else begin
                                $display("[%0t] [SLAVE] Master NACK → dur", $time);
                                sl_in_read <= 1'b0;
                            end
                            sl_bit_cnt <= 4'd0;
                        end else
                            sl_bit_cnt <= sl_bit_cnt + 4'd1;
                    end
                end

                // ── SCL Falling: ACK sür / Veri gönder ───────────────────
                if (sf_scl_fall) begin

                    // ── ADRES FAZI ─────────────────────────────────────────
                    if (sl_addr_phase) begin
                        if (sl_bit_cnt == 4'd8) begin
                            sl_rw_bit <= sl_shift_rx[0];
                            if (!slave_nack_force &&
                                sl_shift_rx[7:1] == slave_addr_cfg) begin
                                slave_sda_drive <= 1'b1;  // ACK
                                sl_matched <= 1'b1;
                                $display("[%0t] [SLAVE] Addr=0x%02h R/W=%b → ACK ✓",
                                         $time, sl_shift_rx[7:1], sl_shift_rx[0]);
                            end else begin
                                slave_sda_drive <= 1'b0;  // NACK
                                sl_matched <= 1'b0;
                                $display("[%0t] [SLAVE] Addr=0x%02h ≠ 0x%02h → NACK ✗",
                                         $time, sl_shift_rx[7:1], slave_addr_cfg);
                            end
                        end else if (sl_bit_cnt >= 4'd9) begin
                            slave_sda_drive <= 1'b0;
                            sl_addr_phase   <= 1'b0;
                            sl_bit_cnt      <= 4'd0;
                            sl_shift_rx     <= '0;
                            if (sl_matched && sl_rw_bit) begin
                                sl_in_read  <= 1'b1;
                                sl_shift_tx <= {slave_tx_data[6:0], 1'b0};
                                slave_sda_drive <= ~slave_tx_data[7];
                                $display("[%0t] [SLAVE] Read modu → 0x%02h gönderilecek",
                                         $time, slave_tx_data);
                            end
                        end else begin
                            slave_sda_drive <= 1'b0;
                        end

                    // ── WRITE VERİ FAZI ───────────────────────────────────
                    end else if (!sl_in_read && sl_matched) begin
                        if (sl_bit_cnt == 4'd8) begin
                            sl_received_bytes[sl_rx_count] <= sl_shift_rx;
                            sl_rx_count <= sl_rx_count + 1;
                            $display("[%0t] [SLAVE] Write byte alındı: 0x%02h → ACK ✓",
                                     $time, sl_shift_rx);
                            slave_sda_drive <= 1'b1;  // ACK
                        end else if (sl_bit_cnt >= 4'd9) begin
                            slave_sda_drive <= 1'b0;
                            sl_bit_cnt      <= 4'd0;
                            sl_shift_rx     <= '0;
                        end else begin
                            slave_sda_drive <= 1'b0;
                        end

                    // ── READ VERİ FAZI ────────────────────────────────────
                    end else if (sl_in_read && sl_matched) begin
                        if (sl_bit_cnt < 4'd8) begin
                            // Bit gönder: bit=1 → drive=0, bit=0 → drive=1
                            slave_sda_drive <= ~sl_shift_tx[7];
                            sl_shift_tx <= {sl_shift_tx[6:0], 1'b0};
                        end else begin
                            slave_sda_drive <= 1'b0;  // ACK/NACK bekleme
                        end

                    end else begin
                        slave_sda_drive <= 1'b0;
                    end
                end
            end
        end
    end

    // =========================================================================
    // Bus Monitör — Byte yakalama
    // =========================================================================
    logic [7:0]  mon_byte;
    logic [3:0]  mon_cnt;
    logic        mon_active;
    int          mon_byte_num;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            mon_byte     <= '0;
            mon_cnt      <= '0;
            mon_active   <= 1'b0;
            mon_byte_num <= 0;
        end else begin
            if (sf_start) begin
                mon_active   <= 1'b1;
                mon_cnt      <= 4'd0;
                mon_byte     <= '0;
                mon_byte_num <= 0;
            end
            if (sf_stop)
                mon_active <= 1'b0;

            if (mon_active && sf_scl_rise) begin
                mon_byte <= {mon_byte[6:0], sda_bus};
                mon_cnt  <= mon_cnt + 4'd1;
                if (mon_cnt == 4'd7) begin
                    mon_byte_num <= mon_byte_num + 1;
                    $display("[%0t] [MON] Byte #%0d = 0x%02h (bin: %8b)",
                             $time, mon_byte_num + 1,
                             {mon_byte[6:0], sda_bus},
                             {mon_byte[6:0], sda_bus});
                end
                if (mon_cnt == 4'd8) begin
                    // 9. bit = ACK/NACK
                    if (sda_bus == 1'b0)
                        $display("[%0t] [MON] → ACK", $time);
                    else
                        $display("[%0t] [MON] → NACK", $time);
                    mon_cnt <= 4'd0;
                end
            end
        end
    end

    // Bus olay logları
    always_ff @(posedge clk) begin
        if (sf_start)
            $display("[%0t] [BUS] ▶▶▶ START ▶▶▶", $time);
        if (sf_stop)
            $display("[%0t] [BUS] ◀◀◀ STOP  ◀◀◀", $time);
    end

    // =========================================================================
    // Test Yardımcıları
    // =========================================================================
    int test_pass = 0;
    int test_fail = 0;

    task automatic check(input string name, input logic condition);
        if (condition) begin
            $display("[%0t]   ✓ PASS: %s", $time, name);
            test_pass++;
        end else begin
            $display("[%0t]   ✗ FAIL: %s", $time, name);
            test_fail++;
        end
    endtask

    task automatic reset_master();
        en = 0; start_cmd = 0; stop_cmd = 0;
        read_nwrite = 0; ack_ctrl = 0;
        addr = '0; fifo_clr = 0;
        tx_data = '0; tx_valid = 0; rx_ready = 0;
        prescale = PRESCALE_VAL[7:0];
    endtask

    task automatic wait_not_busy(input int max_cycles = 100000);
        int cnt = 0;
        while (busy && cnt < max_cycles) begin
            @(posedge clk);
            cnt++;
        end
        // Birkaç prescale cycle daha bekle
        repeat (PRESCALE_VAL * 10) @(posedge clk);
        if (cnt >= max_cycles)
            $display("[%0t] [WARN] wait_not_busy timeout!", $time);
    endtask

    task automatic tx_push(input logic [7:0] data);
        @(posedge clk);
        tx_data  = data;
        tx_valid = 1;
        @(posedge clk);
        tx_valid = 0;
    endtask

    // =========================================================================
    // Ana Test Akışı
    // =========================================================================
    initial begin
        $display("╔══════════════════════════════════════════════════╗");
        $display("║  I2C Master — Protokol Seviyesi Testbench        ║");
        $display("╚══════════════════════════════════════════════════╝");

        if ($test$plusargs("trace")) begin
            $dumpfile("sim/vcd/trace.vcd");
            $dumpvars(0, i2c_ip_tb);
        end

        reset_master();
        slave_sda_drive = 0;
        #100;
        rst_n = 1'b1;
        repeat (20) @(posedge clk);

        // ═══════════════════════════════════════════════════════════════
        // TEST 1: I2C Write — 1 byte, slave ACK
        // ═══════════════════════════════════════════════════════════════
        begin
            $display("\n╔═ TEST 1: Write 1 byte (addr=0x50, data=0xA5) ═════╗");
            slave_addr_cfg   = 7'h50;
            slave_nack_force = 1'b0;
            sl_rx_count = 0;

            tx_push(8'hA5);

            addr        = 7'h50;
            read_nwrite = 1'b0;
            en          = 1'b1;
            start_cmd   = 1'b1;
            @(posedge clk);
            start_cmd   = 1'b0;

            // Busy olmasını bekle
            repeat (10) @(posedge clk);
            check("Busy aktif", busy == 1'b1);

            // done pulse bekle (addr ACK sonrası veya data ACK sonrası)
            begin
                int wait_cnt = 0;
                while (!done && wait_cnt < 100000) begin
                    @(posedge clk);
                    wait_cnt++;
                end
            end

            // STOP gönder
            stop_cmd = 1'b1;
            @(posedge clk);
            stop_cmd = 1'b0;

            wait_not_busy();

            check("ACK hatası yok", ack_error == 1'b0);
            check("Arbitrasyon kaybı yok", arb_lost == 1'b0);
            check("Timeout yok", timeout_flag == 1'b0);
            check("TX FIFO boş", tx_empty == 1'b1);
            check("Slave byte aldı", sl_rx_count > 0);
            if (sl_rx_count > 0)
                check("Slave doğru byte aldı (0xA5)",
                      sl_received_bytes[0] == 8'hA5);

            en = 0;
            repeat (100) @(posedge clk);
            $display("╚═══════════════════════════════════════════════════╝");
        end

        // ═══════════════════════════════════════════════════════════════
        // TEST 2: I2C Write — yanlış adres → NACK
        // ═══════════════════════════════════════════════════════════════
        begin
            $display("\n╔═ TEST 2: Write yanlış adres (0x60≠0x50) → NACK ═══╗");
            slave_addr_cfg   = 7'h50;
            slave_nack_force = 1'b0;

            tx_push(8'h33);

            addr        = 7'h60;  // Yanlış adres
            read_nwrite = 1'b0;
            en          = 1'b1;
            start_cmd   = 1'b1;
            @(posedge clk);
            start_cmd   = 1'b0;

            repeat (10) @(posedge clk);
            check("Busy aktif", busy == 1'b1);

            wait_not_busy();

            check("ACK hatası VAR (NACK bekleniyor)", ack_error == 1'b1);
            check("Arbitrasyon kaybı yok", arb_lost == 1'b0);

            en = 0;
            fifo_clr = 1; @(posedge clk); fifo_clr = 0;
            repeat (100) @(posedge clk);
            $display("╚═══════════════════════════════════════════════════╝");
        end

        // ═══════════════════════════════════════════════════════════════
        // TEST 3: I2C Read — 1 byte
        // ═══════════════════════════════════════════════════════════════
        begin
            $display("\n╔═ TEST 3: Read 1 byte (slave → 0xBE) ══════════════╗");
            slave_addr_cfg   = 7'h50;
            slave_tx_data    = 8'hBE;
            slave_nack_force = 1'b0;

            addr        = 7'h50;
            read_nwrite = 1'b1;    // READ
            ack_ctrl    = 1'b0;    // NACK (tek byte okuma)
            en          = 1'b1;
            start_cmd   = 1'b1;
            @(posedge clk);
            start_cmd   = 1'b0;

            repeat (10) @(posedge clk);
            check("Busy aktif", busy == 1'b1);

            // STOP gönder
            stop_cmd = 1;
            @(posedge clk);
            stop_cmd = 0;

            wait_not_busy();

            check("ACK hatası yok", ack_error == 1'b0);
            check("RX FIFO'da veri var", rx_empty == 1'b0);

            if (rx_valid) begin
                $display("[%0t] [TB] RX'ten okunan: 0x%02h", $time, rx_data);
                check("Okunan veri doğru (0xBE)", rx_data == 8'hBE);
                rx_ready = 1; @(posedge clk); rx_ready = 0;
            end else begin
                check("RX FIFO'da veri var (rx_valid)", 1'b0);
            end

            en = 0;
            repeat (100) @(posedge clk);
            $display("╚═══════════════════════════════════════════════════╝");
        end

        // ═══════════════════════════════════════════════════════════════
        // TEST 4: I2C Write — 2 byte arka arkaya
        // ═══════════════════════════════════════════════════════════════
        begin
            $display("\n╔═ TEST 4: Write 2 byte (0xDE, 0xAD) ═══════════════╗");
            slave_addr_cfg   = 7'h50;
            slave_nack_force = 1'b0;
            sl_rx_count = 0;

            tx_push(8'hDE);
            tx_push(8'hAD);

            addr        = 7'h50;
            read_nwrite = 1'b0;
            en          = 1'b1;
            start_cmd   = 1'b1;
            @(posedge clk);
            start_cmd   = 1'b0;

            repeat (10) @(posedge clk);
            check("Busy aktif", busy == 1'b1);

            // Her iki byte gönderilsin
            begin
                int done_cnt = 0;
                int wait_cnt = 0;
                while (done_cnt < 2 && wait_cnt < 200000) begin
                    @(posedge clk);
                    if (done) done_cnt++;
                    wait_cnt++;
                end
                $display("[%0t] [TB] %0d byte gönderildi", $time, done_cnt);
            end

            // STOP
            stop_cmd = 1; @(posedge clk); stop_cmd = 0;

            wait_not_busy();

            check("ACK hatası yok", ack_error == 1'b0);
            check("TX FIFO boş", tx_empty == 1'b1);
            check("Slave 2 byte aldı", sl_rx_count >= 2);
            if (sl_rx_count >= 2) begin
                check("1. byte doğru (0xDE)", sl_received_bytes[0] == 8'hDE);
                check("2. byte doğru (0xAD)", sl_received_bytes[1] == 8'hAD);
            end

            en = 0;
            repeat (100) @(posedge clk);
            $display("╚═══════════════════════════════════════════════════╝");
        end

        // ═══════════════════════════════════════════════════════════════
        // SONUÇ RAPORU
        // ═══════════════════════════════════════════════════════════════
        $display("\n");
        $display("╔══════════════════════════════════════════════════╗");
        $display("║              TEST SONUÇLARI                      ║");
        $display("╠══════════════════════════════════════════════════╣");
        $display("║  PASS : %2d                                       ║", test_pass);
        $display("║  FAIL : %2d                                       ║", test_fail);
        if (test_fail == 0)
            $display("║  ✅ TÜM TESTLER BAŞARILI                         ║");
        else
            $display("║  ❌ BAŞARISIZ TESTLER MEVCUT                     ║");
        $display("╚══════════════════════════════════════════════════╝");

        #500;
        $finish;
    end

    // Güvenlik timeout
    initial begin
        #50_000_000;
        $display("[TB] 50ms SİMÜLASYON TIMEOUT!");
        $finish;
    end

endmodule : i2c_ip_tb
