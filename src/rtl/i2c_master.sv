// =============================================================================
// Dosya    : i2c_master.sv
// Proje    : I2C Master IP
// Yazar    : Furkan Yıldırım
// Açıklama : Sentezlenebilir, tam özellikli I2C Master çekirdeği.
//
//  Özellikler:
//  ─ Standard (100 kHz) / Fast (400 kHz) hız seçimi (prescale parametrik)
//  ─ 7-bit adresleme, Write ve Read işlemleri
//  ─ TX/RX FIFO (fifo_parametric.sv — FWFT, asenkron aktif-low reset)
//  ─ SCL üretimi: yarım periyot sayacı (prescale_i ile ayarlanabilir)
//  ─ Clock Stretching: SCL HIGH bırakıldıktan sonra scl_in=1 beklenir
//  ─ Arbitrasyon kaybı: SDA=1 sürülürken sda_in=0 görülürse kayıp
//  ─ Timeout: 25 ms sabit (SYS_CLK_HZ parametresiyle hesaplanır)
//  ─ Open-drain modeli:
//      scl_oe_o=1 → SCL pini Hi-Z (pull-up HIGH yapar)
//      scl_oe_o=0 → SCL pini LOW'a sürülür
//      sda_oe_o=1 → SDA pini Hi-Z (pull-up HIGH yapar)
//      sda_oe_o=0 → SDA pini LOW'a sürülür
//      Bit '1' göndermek için: oe=1 (Hi-Z → pull-up → HIGH)
//      Bit '0' göndermek için: oe=0 (sür → LOW)
//  ─ Asenkron aktif-low reset (rst_ni)
//  ─ Tüm çıkışlar kayıtlı (registered)
//
//  SCL Çıkış Stratejisi:
//  ─ scl_q iç sayaç tarafından üretilen dahili saat sinyalidir
//  ─ Aktif veri fazlarında scl_oe_o doğrudan scl_q'yu takip eder:
//      scl_q=1 → scl_oe_o=1 (Hi-Z, SCL HIGH)
//      scl_q=0 → scl_oe_o=0 (sür, SCL LOW)
//  ─ IDLE/TIMEOUT: scl_oe_o=1 (Hi-Z, bus serbest)
//  ─ START/STOP: özel zamanlama dizisi
// =============================================================================

`timescale 1ns / 1ps

import i2c_ip_pkg::*;

module i2c_master #(
    parameter int SYS_CLK_HZ    = i2c_ip_pkg::SYS_CLK_HZ,
    parameter int DEF_PRESCALE  = i2c_ip_pkg::SCL_DIV_STD,
    parameter int TX_FIFO_DEPTH = i2c_ip_pkg::TX_FIFO_DEPTH,
    parameter int RX_FIFO_DEPTH = i2c_ip_pkg::RX_FIFO_DEPTH
) (
    input  logic        clk_i,
    input  logic        rst_ni,         // Asenkron aktif-low reset
    // Kontrol
    input  logic [7:0]  prescale_i,     // SCL yarım-periyot sayacı
    input  logic        en_i,
    input  logic        start_i,
    input  logic        stop_i,
    input  logic        read_nwrite_i,
    input  logic        ack_ctrl_i,     // Read: 1=ACK, 0=NACK
    input  logic [6:0]  addr_i,
    input  logic        fifo_clr_i,
    // TX FIFO
    input  logic [7:0]  tx_data_i,
    input  logic        tx_valid_i,
    output logic        tx_ready_o,
    // RX FIFO
    output logic [7:0]  rx_data_o,
    output logic        rx_valid_o,
    input  logic        rx_ready_i,
    // Durum
    output logic        busy_o,
    output logic        done_o,
    output logic        ack_error_o,
    output logic        arb_lost_o,
    output logic        timeout_o,
    output logic        tx_full_o,
    output logic        tx_empty_o,
    output logic        rx_full_o,
    output logic        rx_empty_o,
    // I2C Bus (Open-drain)
    //   Dış devre: assign SCL_pad = scl_oe_o ? 1'bz : 1'b0;
    //              assign SDA_pad = sda_oe_o ? 1'bz : 1'b0;
    input  logic        scl_in_i,
    input  logic        sda_in_i,
    output logic        scl_oe_o,       // 1=Hi-Z (SCL HIGH), 0=sür (SCL LOW)
    output logic        sda_oe_o        // 1=Hi-Z (SDA HIGH), 0=sür (SDA LOW)
);

// =============================================================================
// İÇ SİNYAL TANIMLAMALARI
// =============================================================================

    // FSM
    i2c_state_t state_q, state_d;

    // SCL Yarım Periyot Sayacı
    logic [7:0]  half_cnt_q;
    logic        half_done;     // COMB: Yarım periyot doldu
    logic        scl_q;         // REG: Dahili SCL değeri
    logic        scl_q_prev;    // REG: Önceki SCL (kenar tespiti)
    logic        scl_en;        // COMB: Sayaç aktif
    logic        scl_posedge;   // COMB: SCL 0→1 geçişi
    logic        scl_negedge;   // COMB: SCL 1→0 geçişi
    logic        stretch_det;   // COMB: Clock stretching aktif

    // Bit Sayacı & Kaydırma Registerleri
    logic [3:0]  bit_cnt_q;     // 4-bit: 0..8 aralığında sayar
    logic [7:0]  shift_tx_q;
    logic [7:0]  shift_rx_q;

    // Pending Kayıtları
    logic        start_pend_q;
    logic        stop_pend_q;
    logic [6:0]  addr_q;
    logic        rnw_q;

    // Arbitrasyon
    logic        arb_lost_det;  // COMB

    // Timeout
    localparam int TIMEOUT_VAL_INT = i2c_ip_pkg::TIMEOUT_VAL;
    localparam int TO_W            = i2c_ip_pkg::TIMEOUT_W;
    logic [TO_W-1:0] timeout_cnt_q;
    logic            timeout_det;   // COMB

    // FIFO
    logic        tx_rd_ready;
    logic        tx_rd_valid;
    logic [7:0]  tx_rd_data;
    logic        tx_wr_valid_eff;
    logic        rx_wr_valid;
    logic        rx_wr_ready;
    logic [7:0]  rx_wr_data;
    logic        tx_full_int,  tx_empty_int;
    logic        rx_full_int,  rx_empty_int;
    logic        fifo_rst_n;    // COMB

// =============================================================================
//  FIFO ÖRNEKLEME
// =============================================================================

    assign fifo_rst_n      = rst_ni & ~fifo_clr_i;
    assign tx_wr_valid_eff = tx_valid_i & ~fifo_clr_i;

    fifo_parametric #(
        .WIDTH (8),
        .DEPTH (TX_FIFO_DEPTH)
    ) u_tx_fifo (
        .clk_i      (clk_i),
        .rst_ni     (fifo_rst_n),
        .wr_valid_i (tx_wr_valid_eff),
        .wr_ready_o (tx_ready_o),
        .din_i      (tx_data_i),
        .rd_valid_o (tx_rd_valid),
        .rd_ready_i (tx_rd_ready),
        .dout_o     (tx_rd_data),
        .full_o     (tx_full_int),
        .empty_o    (tx_empty_int)
    );

    fifo_parametric #(
        .WIDTH (8),
        .DEPTH (RX_FIFO_DEPTH)
    ) u_rx_fifo (
        .clk_i      (clk_i),
        .rst_ni     (fifo_rst_n),
        .wr_valid_i (rx_wr_valid),
        .wr_ready_o (rx_wr_ready),
        .din_i      (rx_wr_data),
        .rd_valid_o (rx_valid_o),
        .rd_ready_i (rx_ready_i),
        .dout_o     (rx_data_o),
        .full_o     (rx_full_int),
        .empty_o    (rx_empty_int)
    );

    assign tx_full_o  = tx_full_int;
    assign tx_empty_o = tx_empty_int;
    assign rx_full_o  = rx_full_int;
    assign rx_empty_o = rx_empty_int;

// =============================================================================
// SCL YARIMI PERİYOT SAYACI
// =============================================================================
//
// Yöntem: Tek sayaç, her half_done'da scl_q çevrilir → %50 duty cycle.
// scl_q dahili saat; scl_oe_o ise SCL pinini süren çıkıştır.
//
// Aktif veri fazlarında scl_oe_o = scl_q (FSM tarafından atanır)
// Bu sayede SCL pini toggle eder:
//   scl_q=1 → scl_oe_o=1 → Hi-Z → pull-up → SCL HIGH
//   scl_q=0 → scl_oe_o=0 → sür  → SCL LOW
//
// Clock Stretching:
//   scl_q=1 (master HIGH bıraktı) ancak scl_in_i=0 (pin hâlâ LOW) →
//   slave stretching yapıyor. Sayaç dondurulur.

    // Stretch tespiti: scl_q=1 ve pin HIGH olmalı ama LOW
    // scl_oe_o=1 (Hi-Z) kontrolü gerekli — stretch sadece biz bıraktığımızda olur
    assign stretch_det = scl_q & scl_oe_o & (~scl_in_i);

    // Sayaç: IDLE/TIMEOUT değilse ve stretch yoksa çalışır
    assign scl_en   = en_i &&
                      (state_q != ST_IDLE)    &&
                      (state_q != ST_TIMEOUT) &&
                      (~stretch_det);

    assign half_done = (half_cnt_q == prescale_i - 8'd1);

    always_ff @(posedge clk_i or negedge rst_ni) begin : scl_counter
        if (!rst_ni) begin
            half_cnt_q <= '0;
            scl_q      <= 1'b1;
            scl_q_prev <= 1'b1;
        end else begin
            scl_q_prev <= scl_q;
            if (!en_i) begin
                half_cnt_q <= '0;
                scl_q      <= 1'b1;
            end else if (scl_en) begin
                if (half_done) begin
                    half_cnt_q <= '0;
                    scl_q      <= ~scl_q;
                end else begin
                    half_cnt_q <= half_cnt_q + 8'd1;
                end
            end
            // stretch_det=1 → sayaç ve scl_q dondurulur
        end
    end

    assign scl_posedge = ( scl_q & ~scl_q_prev);
    assign scl_negedge = (~scl_q &  scl_q_prev);

// =============================================================================
//  ARBİTRASYON KAYBI
// =============================================================================
//
// SCL HIGH iken master SDA=Hi-Z (bit=1) sürüyorsa ama sda_in=0 →
// Başka bir master SDA'yı LOW çekmiş → Arbitrasyon kaybı.
// sda_oe_o=1 demek biz SDA'yı serbest bıraktık (HIGH olmalı),
// ama pin LOW ise başkası sürüyor demektir.

    assign arb_lost_det = scl_q             &&   // SCL HIGH anında kontrol
                          sda_oe_o          &&   // Biz Hi-Z (HIGH bekliyoruz)
                          (~sda_in_i)       &&   // Pin LOW → başkası var
                          ( (state_q == ST_ADDR     && bit_cnt_q < 4'd8) ||
                            (state_q == ST_WRITE    && bit_cnt_q < 4'd8) ||
                            (state_q == ST_READ_ACK && bit_cnt_q == 4'd8) );

// =============================================================================
//  TIMEOUT SAYACI
// =============================================================================
//
// FSM aktif durumlarda sayaç çalışır.
// half_done (bus ilerleme gösteriyorsa) her olduğunda sayaç sıfırlanır.
// TIMEOUT_VAL çevrim dolunca timeout_o=1 ve FSM ST_TIMEOUT'a geçer.

    assign timeout_det = (timeout_cnt_q == TIMEOUT_VAL_INT[TO_W-1:0] - 1);

    always_ff @(posedge clk_i or negedge rst_ni) begin : timeout_counter
        if (!rst_ni) begin
            timeout_cnt_q <= '0;
            timeout_o     <= 1'b0;
        end else begin
            if (state_q == ST_IDLE || state_q == ST_TIMEOUT || !en_i) begin
                timeout_cnt_q <= '0;
                timeout_o     <= 1'b0;
            end else if (half_done) begin
                // Bus ilerledi, timeout sayacını sıfırla
                timeout_cnt_q <= '0;
            end else if (timeout_det) begin
                timeout_o <= 1'b1;
            end else begin
                timeout_cnt_q <= timeout_cnt_q + 1'b1;
            end
        end
    end

// =============================================================================
//  PENDING FLAG KAYITLARI
// =============================================================================

    always_ff @(posedge clk_i or negedge rst_ni) begin : pending_regs
        if (!rst_ni) begin
            start_pend_q <= 1'b0;
            stop_pend_q  <= 1'b0;
            addr_q       <= '0;
            rnw_q        <= 1'b0;
        end else begin
            if (!en_i) begin
                start_pend_q <= 1'b0;
                stop_pend_q  <= 1'b0;
            end else begin
                // Start isteği: sadece IDLE'da kabul et
                if (start_i && (state_q == ST_IDLE)) begin
                start_pend_q <= 1'b1;
                addr_q       <= addr_i;
                rnw_q        <= read_nwrite_i;
            end
            // Stop isteği: her zaman kabul et
            if (stop_i)
                stop_pend_q <= 1'b1;
            // START tüketildi: ADDR fazına geçildiğinde
            if (state_q == ST_START && state_d == ST_ADDR)
                start_pend_q <= 1'b0;
            // STOP tüketildi
            if (state_q == ST_STOP && state_d == ST_IDLE)
                stop_pend_q <= 1'b0;
            end
        end
    end

// =============================================================================
//  ANA FSM — KAYITLI (SENKRON) BLOK
// =============================================================================
//
// Open-drain polarite kuralları:
//   Bit '1' göndermek: sda_oe_o = 1 (Hi-Z → pull-up → SDA HIGH)
//   Bit '0' göndermek: sda_oe_o = 0 (sür → SDA LOW)
//   Yani: sda_oe_o = shift_tx_q[bit_pozisyonu]
//
// SCL çıkışı:
//   Aktif veri/ACK fazlarında: scl_oe_o = scl_q
//   IDLE/TIMEOUT: scl_oe_o = 1 (Hi-Z)
//   START/STOP: özel dizilim
//
// Bit sayacı:
//   bit_cnt_q: 8'den 0'a sayar
//   8 = byte başlangıcı (FIFO'dan al veya shift yükle)
//   7..1 = veri bitleri (MSB first)
//   0 = son bit gönderildi/alındı → ACK fazına geçiş

    always_ff @(posedge clk_i or negedge rst_ni) begin : fsm_seq
        if (!rst_ni) begin
            state_q     <= ST_IDLE;
            bit_cnt_q   <= 4'd8;
            shift_tx_q  <= '0;
            shift_rx_q  <= '0;
            scl_oe_o    <= 1'b1;
            sda_oe_o    <= 1'b1;
            busy_o      <= 1'b0;
            done_o      <= 1'b0;
            ack_error_o <= 1'b0;
            arb_lost_o  <= 1'b0;
        end else begin
            done_o <= 1'b0; // Her çevrim sıfırla (nabız/pulse çıkış)

            // ── Arbitrasyon Kaybı (en yüksek öncelik) ─────────────────────────
            if (arb_lost_det) begin
                arb_lost_o <= 1'b1;
                state_q    <= ST_TIMEOUT;
                sda_oe_o   <= 1'b1;   // Bus'ı bırak
                scl_oe_o   <= 1'b1;
                busy_o     <= 1'b0;

            // ── Timeout ───────────────────────────────────────────────────────
            end else if (timeout_o && state_q != ST_IDLE && state_q != ST_TIMEOUT) begin
                state_q  <= ST_TIMEOUT;
                sda_oe_o <= 1'b1;
                scl_oe_o <= 1'b1;
                busy_o   <= 1'b0;

            // ── Normal FSM ────────────────────────────────────────────────────
            end else begin
                if (!en_i) begin
                    state_q   <= ST_IDLE;
                    scl_oe_o  <= 1'b1;
                    sda_oe_o  <= 1'b1;
                    busy_o    <= 1'b0;
                    bit_cnt_q <= 4'd8;
                end else begin
                    state_q <= state_d;

                    case (state_q)

                        // ---------------------------------------------------------
                        // ST_IDLE: Bus boşta. SCL ve SDA Hi-Z.
                        // ---------------------------------------------------------
                        ST_IDLE: begin
                            scl_oe_o    <= 1'b1;   // SCL Hi-Z (HIGH)
                            sda_oe_o    <= 1'b1;   // SDA Hi-Z (HIGH)
                            bit_cnt_q   <= 4'd8;
                            if (state_d == ST_START) begin
                                busy_o      <= 1'b1;
                                ack_error_o <= 1'b0;
                                arb_lost_o  <= 1'b0;
                            end
                        end

                        // ---------------------------------------------------------
                        // ST_START: START koşulu üretimi
                        // ---------------------------------------------------------
                        ST_START: begin
                            sda_oe_o <= 1'b0; // SDA anında LOW'a çekilir (START condition)
                            scl_oe_o <= 1'b1; // SCL 5us daha HIGH kalmaya devam eder
                            
                            if (half_done) begin
                                // 5us (prescale) geçtikten sonra scl_q toggle ile 0'a düşecektir
                                // Bu anda Adres register'ı hazırlanır:
                                shift_tx_q <= {addr_q, rnw_q};
                                bit_cnt_q  <= 4'd8;
                            end
                        end

                        // ---------------------------------------------------------
                        // ST_ADDR: 7-bit adres + R/W biti seri gönderim
                        // ---------------------------------------------------------
                        ST_ADDR: begin
                            scl_oe_o <= scl_q;
                            if (scl_negedge) begin
                                if (bit_cnt_q == 4'd0) begin
                                    sda_oe_o  <= 1'b1;
                                end else begin
                                    sda_oe_o   <= shift_tx_q[7];
                                    shift_tx_q <= {shift_tx_q[6:0], 1'b0};
                                    bit_cnt_q  <= bit_cnt_q - 4'd1;
                                end
                            end
                        end

                        // ---------------------------------------------------------
                        // ST_ADDR_ACK: Slave'den ACK bekleme
                        // ---------------------------------------------------------
                        ST_ADDR_ACK: begin
                            scl_oe_o <= scl_q;
                            sda_oe_o <= 1'b1;
                            if (scl_posedge) begin
                                if (sda_in_i)
                                    ack_error_o <= 1'b1;
                                bit_cnt_q <= 4'd8;
                            end
                        end

                        // ---------------------------------------------------------
                        // ST_WRITE: TX FIFO → I2C
                        // ---------------------------------------------------------
                        ST_WRITE: begin
                            scl_oe_o <= scl_q;
                            if (scl_negedge) begin
                                if (bit_cnt_q == 4'd8) begin
                                    shift_tx_q <= {tx_rd_data[6:0], 1'b0};
                                    sda_oe_o   <= tx_rd_data[7];
                                    bit_cnt_q  <= 4'd7;
                                end else if (bit_cnt_q == 4'd0) begin
                                    sda_oe_o  <= 1'b1;
                                end else begin
                                    sda_oe_o   <= shift_tx_q[7];
                                    shift_tx_q <= {shift_tx_q[6:0], 1'b0};
                                    bit_cnt_q  <= bit_cnt_q - 4'd1;
                                end
                            end
                        end

                        // ---------------------------------------------------------
                        // ST_WRITE_ACK: Write byte sonrası slave ACK bekleme
                        // ---------------------------------------------------------
                        ST_WRITE_ACK: begin
                            scl_oe_o <= scl_q;
                            sda_oe_o <= 1'b1;
                            if (scl_posedge) begin
                                if (sda_in_i)
                                    ack_error_o <= 1'b1;
                                else
                                    done_o <= 1'b1;
                                bit_cnt_q <= 4'd8;
                            end
                        end

                        // ---------------------------------------------------------
                        // ST_READ: Slave → Master byte alımı
                        // ---------------------------------------------------------
                        ST_READ: begin
                            scl_oe_o <= scl_q;
                            sda_oe_o <= 1'b1;
                            if (scl_posedge) begin
                                shift_rx_q <= {shift_rx_q[6:0], sda_in_i};
                                if (bit_cnt_q == 4'd1) begin
                                    bit_cnt_q <= 4'd0;
                                    done_o    <= 1'b1;
                                end else begin
                                    bit_cnt_q <= bit_cnt_q - 4'd1;
                                end
                            end
                        end

                        // ---------------------------------------------------------
                        // ST_READ_ACK: Master ACK/NACK gönderimi
                        // ---------------------------------------------------------
                        ST_READ_ACK: begin
                            scl_oe_o <= scl_q;
                            if (scl_negedge) begin
                                sda_oe_o <= (ack_ctrl_i && !stop_pend_q) ? 1'b0 : 1'b1;
                            end
                            if (scl_posedge) begin
                                bit_cnt_q <= 4'd8;
                            end
                        end

                        // ---------------------------------------------------------
                        // ST_STOP: STOP koşulu üretimi
                        // ---------------------------------------------------------
                        ST_STOP: begin
                            if (scl_negedge) begin
                                sda_oe_o <= 1'b0;
                                scl_oe_o <= 1'b0;
                            end
                            if (half_done && ~scl_q) begin
                                scl_oe_o <= 1'b1;
                            end
                            if (half_done && scl_q) begin
                                if (!sda_oe_o) begin
                                    sda_oe_o <= 1'b1;
                                    done_o   <= 1'b1;
                                    busy_o   <= 1'b0;
                                end
                            end
                        end

                        // ---------------------------------------------------------
                        // ST_REP_START: Repeated START
                        // ---------------------------------------------------------
                        ST_REP_START: begin
                            scl_oe_o <= scl_q;
                            if (scl_negedge) begin
                                sda_oe_o <= 1'b1;
                            end
                            if (half_done && scl_q) begin
                                sda_oe_o   <= 1'b0;
                                shift_tx_q <= {addr_q, rnw_q};
                                bit_cnt_q  <= 4'd8;
                            end
                        end

                        // ---------------------------------------------------------
                        // ST_TIMEOUT: Bus bırakma
                        // ---------------------------------------------------------
                        ST_TIMEOUT: begin
                            scl_oe_o <= 1'b1;
                            sda_oe_o <= 1'b1;
                            busy_o   <= 1'b0;
                        end

                        default: state_q <= ST_IDLE;

                    endcase
                end
            end
        end
    end

// =============================================================================
// FSM KOMBİNASYONEL BLOK
// =============================================================================

    always_comb begin : fsm_comb
        // Varsayılanlar (latch önleme)
        state_d     = state_q;
        tx_rd_ready = 1'b0;
        rx_wr_valid = 1'b0;
        rx_wr_data  = {shift_rx_q[6:0], sda_in_i};

        case (state_q)

            // IDLE → START: Bus serbest ve start isteği var
            ST_IDLE: begin
                if (start_pend_q && scl_in_i && sda_in_i && en_i)
                    state_d = ST_START;
            end

            // START → ADDR: SCL LOW fazına geçildiğinde
            ST_START: begin
                // İlk half_done (5us bekleyiş tamamlandı)
                if (half_done)
                    state_d = ST_ADDR;
            end

            // ADDR → ADDR_ACK: 8 bit gönderildikten sonra
            ST_ADDR: begin
                if (scl_negedge && (bit_cnt_q == 4'd0))
                    state_d = ST_ADDR_ACK;
            end

            // ADDR_ACK → WRITE/READ veya STOP
            ST_ADDR_ACK: begin
                if (scl_posedge) begin
                    if (sda_in_i)
                        state_d = ST_STOP;   // NACK → STOP
                    else
                        state_d = rnw_q ? ST_READ : ST_WRITE;
                end
            end

            // WRITE: FIFO'dan byte tüket + durum geçişi
            ST_WRITE: begin
                // Yeni byte başlangıcında FIFO'dan oku
                if (scl_negedge && (bit_cnt_q == 4'd8) && tx_rd_valid)
                    tx_rd_ready = 1'b1;
                // 8 bit gönderildi → ACK bekle
                if (scl_negedge && (bit_cnt_q == 4'd0))
                    state_d = ST_WRITE_ACK;
            end

            // WRITE_ACK → WRITE (devam) veya STOP
            ST_WRITE_ACK: begin
                if (scl_posedge) begin
                    if (sda_in_i)
                        state_d = ST_STOP;   // NACK → STOP
                    else if (stop_pend_q || !tx_rd_valid)
                        state_d = ST_STOP;   // Veri yok veya stop istendi
                    else
                        state_d = ST_WRITE;  // Devam
                end
            end

            // READ: 8 bit alındığında FIFO'ya yaz
            ST_READ: begin
                if (scl_posedge && (bit_cnt_q == 4'd1)) begin
                    rx_wr_data  = {shift_rx_q[6:0], sda_in_i};
                    rx_wr_valid = rx_wr_ready;
                    state_d     = ST_READ_ACK;
                end
            end

            // READ_ACK → READ (devam) veya STOP
            ST_READ_ACK: begin
                if (half_done && scl_q && bit_cnt_q == 4'd8) begin
                    if (ack_ctrl_i && !stop_pend_q)
                        state_d = ST_READ;   // ACK gönderildi, devam
                    else
                        state_d = ST_STOP;   // NACK → STOP
                end
            end

            // STOP → IDLE
            ST_STOP: begin
                if (half_done && scl_q && !sda_oe_o)
                    state_d = ST_IDLE;
            end

            // REP_START → ADDR
            ST_REP_START: begin
                if (half_done && ~scl_q)
                    state_d = ST_ADDR;
            end

            // TIMEOUT → IDLE: bus serbest olunca
            ST_TIMEOUT: begin
                if (scl_in_i && sda_in_i)
                    state_d = ST_IDLE;
            end

            default: state_d = ST_IDLE;

        endcase
    end

endmodule : i2c_master
