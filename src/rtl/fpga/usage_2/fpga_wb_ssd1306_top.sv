// =============================================================================
// Dosya    : fpga_wb_ssd1306_top.sv
// Hedef    : Digilent Cmod A7-35T (12 MHz)
// Proje    : I2C Wishbone B3 — SSD1306 Demo (v4 — MC_CLR Streaming Fix)
// Yazar    : Furkan Yıldırım
//
// =============================================================================

`timescale 1ns/1ps
import i2c_ip_pkg::*;

module fpga_wb_ssd1306_top (
    input  logic       clk_i,
    input  logic       btn0,
    input  logic       btn1,
    output logic [1:0] led_o,
    inout  logic       pio10,   // SCL (harici 4.7 kΩ pull-up)
    inout  logic       pio11    // SDA
);

// PLL Clock Generate 70Mhz
logic sys_clk;
logic sys_rst_n;

clkrst u_clkrst (
    .clk_i    (clk_i    ),
    .rst_ni   (btn0   ),
    .sys_clk  (sys_clk  ),
    .sys_rst_n(sys_rst_n)
);

// ─────────────────────────────────────────────────────────────────────────────
// I2C Open-Drain  (T=1→Hi-Z/HIGH, T=0→LOW sürülür)
// ─────────────────────────────────────────────────────────────────────────────
    logic scl_oe, sda_oe, scl_in, sda_in;
    IOBUF iobuf_scl (.O(scl_in), .IO(pio10), .I(1'b0), .T(scl_oe));
    IOBUF iobuf_sda (.O(sda_in), .IO(pio11), .I(1'b0), .T(sda_oe));


// ─────────────────────────────────────────────────────────────────────────────
// BTN1 Debounce — 20 ms @ 12 MHz = 240 000 çevrim
// ─────────────────────────────────────────────────────────────────────────────
    logic [17:0] db_cnt;
    logic btn1_s1, btn1_s2, btn1_db, btn1_pulse;

    always_ff @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n) begin
            btn1_s1 <= 0; btn1_s2 <= 0;
            db_cnt <= 0; btn1_db <= 0; btn1_pulse <= 0;
        end else begin
            btn1_s1    <= btn1;
            btn1_s2    <= btn1_s1;
            btn1_pulse <= 1'b0;
            if (btn1_s2 == btn1_db) begin
                db_cnt <= 0;
            end else begin
                if (db_cnt == 18'd239_999) begin
                    btn1_db    <= btn1_s2;
                    btn1_pulse <= btn1_s2;
                    db_cnt     <= 0;
                end else db_cnt <= db_cnt + 1'b1;
            end
        end
    end

// ─────────────────────────────────────────────────────────────────────────────
// Wishbone B3
// ─────────────────────────────────────────────────────────────────────────────
    logic [31:0] wb_dat_i, wb_dat_o;
    logic [7:0]  wb_adr_i;
    logic        wb_we_i, wb_stb_i, wb_cyc_i, wb_ack_o, wb_err_o, irq_o;

    assign wb_cyc_i = wb_stb_i;

    i2c_wb_wrapper #(
        .SYS_CLK_HZ    (70_000_000),
        .TX_FIFO_DEPTH (16),
        .RX_FIFO_DEPTH (16)
    ) u_wrapper (
        .clk_i    (sys_clk),   .rst_ni   (sys_rst_n),
        .wb_dat_i (wb_dat_i), .wb_adr_i (wb_adr_i),
        .wb_we_i  (wb_we_i),  .wb_stb_i (wb_stb_i),
        .wb_cyc_i (wb_cyc_i), .wb_sel_i (4'b1111),
        .wb_dat_o (wb_dat_o), .wb_ack_o (wb_ack_o),
        .wb_err_o (wb_err_o), .irq_o    (irq_o),
        .scl_in_i (scl_in),   .sda_in_i (sda_in),
        .scl_oe_o (scl_oe),   .sda_oe_o (sda_oe)
    );

// ─────────────────────────────────────────────────────────────────────────────
// HELLO Font ROM — 5 karakter × 8 sütun = 40 byte
//   Her byte bir sütun, bit0=üst satır, bit7=alt satır.
// ─────────────────────────────────────────────────────────────────────────────
    logic [7:0] font_rom [0:39];
    initial begin
        // H
        font_rom[0]=8'h7F; font_rom[1]=8'h08; font_rom[2]=8'h08;
        font_rom[3]=8'h08; font_rom[4]=8'h7F; font_rom[5]=8'h00;
        font_rom[6]=8'h00; font_rom[7]=8'h00;
        // E
        font_rom[8]=8'h7F;  font_rom[9]=8'h49;  font_rom[10]=8'h49;
        font_rom[11]=8'h49; font_rom[12]=8'h41; font_rom[13]=8'h00;
        font_rom[14]=8'h00; font_rom[15]=8'h00;
        // L
        font_rom[16]=8'h7F; font_rom[17]=8'h40; font_rom[18]=8'h40;
        font_rom[19]=8'h40; font_rom[20]=8'h40; font_rom[21]=8'h00;
        font_rom[22]=8'h00; font_rom[23]=8'h00;
        // L
        font_rom[24]=8'h7F; font_rom[25]=8'h40; font_rom[26]=8'h40;
        font_rom[27]=8'h40; font_rom[28]=8'h40; font_rom[29]=8'h00;
        font_rom[30]=8'h00; font_rom[31]=8'h00;
        // O
        font_rom[32]=8'h3E; font_rom[33]=8'h41; font_rom[34]=8'h41;
        font_rom[35]=8'h41; font_rom[36]=8'h3E; font_rom[37]=8'h00;
        font_rom[38]=8'h00; font_rom[39]=8'h00;
    end

// ─────────────────────────────────────────────────────────────────────────────
// Mikrocode ROM (62 giriş)
//
//  ROM Düzeni:
//   0-3   : Kurulum
//   4-13  : Init-1 (Display OFF, CLK, MUX, Offset)
//   14-25 : Init-2 (Start line, Charge pump, Mem mode, Seg, COM)
//   26-36 : Init-3 (Kontrast, Precharge, VCOMH, A4, A6 — Display ON YOK)
//   37-45 : Temizleme imleci (col 0-127, page 0-7)
//   46    : MC_CLR 1024  (tek transaction, akışlı 0x00)
//   47-50 : Display ON
//   51-59 : HELLO imleci (col 44-83, page 3)
//   60    : MC_TEXT  (tek 0x40, 40 byte akışlı gönderim)
//   61    : END
// ─────────────────────────────────────────────────────────────────────────────
    localparam [3:0] MC_WR   = 4'h0;
    localparam [3:0] MC_POLL = 4'h1;
    localparam [3:0] MC_DLY  = 4'h2;
    localparam [3:0] MC_CLR  = 4'h3;
    localparam [3:0] MC_TEXT = 4'h4;
    localparam [3:0] MC_END  = 4'hF;

    localparam int ROM_DEPTH = 64;
    logic [43:0] rom [0:ROM_DEPTH-1];

    initial begin : rom_init
        integer k;
        for (k = 0; k < ROM_DEPTH; k++) rom[k] = {MC_END, 8'h0, 32'h0};

        // Kurulum
        rom[0]  = {MC_DLY, 8'h00,            32'd1_200_000}; // 100ms
        rom[1]  = {MC_WR,  WB_ADDR_PRESCALE, 32'd60};        // 100 kHz
        rom[2]  = {MC_WR,  WB_ADDR_ADDR,     32'h3C};
        rom[3]  = {MC_WR,  WB_ADDR_CTRL,     32'h01};        // EN=1

        // Init-1: Display OFF, CLK, MUX, Display Offset
        rom[4]  = {MC_WR, WB_ADDR_TX_DATA, 32'h00};  // ctrl: cmd
        rom[5]  = {MC_WR, WB_ADDR_TX_DATA, 32'hAE};  // Display OFF
        rom[6]  = {MC_WR, WB_ADDR_TX_DATA, 32'hD5};
        rom[7]  = {MC_WR, WB_ADDR_TX_DATA, 32'h80};
        rom[8]  = {MC_WR, WB_ADDR_TX_DATA, 32'hA8};
        rom[9]  = {MC_WR, WB_ADDR_TX_DATA, 32'h3F};
        rom[10] = {MC_WR, WB_ADDR_TX_DATA, 32'hD3};
        rom[11] = {MC_WR, WB_ADDR_TX_DATA, 32'h00};
        rom[12] = {MC_WR, WB_ADDR_CTRL,    32'h03};
        rom[13] = {MC_POLL, WB_ADDR_STATUS, 32'h0};

        // Init-2: Start line, Charge pump, Mem mode horizontal, Seg, COM
        rom[14] = {MC_WR, WB_ADDR_TX_DATA, 32'h00};
        rom[15] = {MC_WR, WB_ADDR_TX_DATA, 32'h40};  // Start line=0
        rom[16] = {MC_WR, WB_ADDR_TX_DATA, 32'h8D};
        rom[17] = {MC_WR, WB_ADDR_TX_DATA, 32'h14};  // Charge pump ON
        rom[18] = {MC_WR, WB_ADDR_TX_DATA, 32'h20};
        rom[19] = {MC_WR, WB_ADDR_TX_DATA, 32'h00};  // Horizontal addr mode
        rom[20] = {MC_WR, WB_ADDR_TX_DATA, 32'hA1};  // Seg remap
        rom[21] = {MC_WR, WB_ADDR_TX_DATA, 32'hC8};  // COM scan dec
        rom[22] = {MC_WR, WB_ADDR_TX_DATA, 32'hDA};
        rom[23] = {MC_WR, WB_ADDR_TX_DATA, 32'h12};
        rom[24] = {MC_WR, WB_ADDR_CTRL,    32'h03};
        rom[25] = {MC_POLL, WB_ADDR_STATUS, 32'h0};

        // Init-3: Kontrast, Precharge, VCOMH, A4(RAM), A6(normal)
        rom[26] = {MC_WR, WB_ADDR_TX_DATA, 32'h00};
        rom[27] = {MC_WR, WB_ADDR_TX_DATA, 32'h81};
        rom[28] = {MC_WR, WB_ADDR_TX_DATA, 32'h7F};  // Contrast 127
        rom[29] = {MC_WR, WB_ADDR_TX_DATA, 32'hD9};
        rom[30] = {MC_WR, WB_ADDR_TX_DATA, 32'hF1};
        rom[31] = {MC_WR, WB_ADDR_TX_DATA, 32'hDB};
        rom[32] = {MC_WR, WB_ADDR_TX_DATA, 32'h40};  // VCOMH
        rom[33] = {MC_WR, WB_ADDR_TX_DATA, 32'hA4};  // All ON resume
        rom[34] = {MC_WR, WB_ADDR_TX_DATA, 32'hA6};  // Normal display
        rom[35] = {MC_WR, WB_ADDR_CTRL,    32'h03};
        rom[36] = {MC_POLL, WB_ADDR_STATUS, 32'h0};

        // Temizleme imleci: tüm ekran (col 0-127, page 0-7)
        rom[37] = {MC_WR, WB_ADDR_TX_DATA, 32'h00};  // ctrl: cmd
        rom[38] = {MC_WR, WB_ADDR_TX_DATA, 32'h21};  // Set Column
        rom[39] = {MC_WR, WB_ADDR_TX_DATA, 32'd0};
        rom[40] = {MC_WR, WB_ADDR_TX_DATA, 32'd127};
        rom[41] = {MC_WR, WB_ADDR_TX_DATA, 32'h22};  // Set Page
        rom[42] = {MC_WR, WB_ADDR_TX_DATA, 32'd0};
        rom[43] = {MC_WR, WB_ADDR_TX_DATA, 32'd7};
        rom[44] = {MC_WR, WB_ADDR_CTRL,    32'h03};
        rom[45] = {MC_POLL, WB_ADDR_STATUS, 32'h0};

        // GDDRAM Temizle — tek transaction, akışlı 1024×0x00
        rom[46] = {MC_CLR, 8'h0, 32'd1024};

        // Display ON — temiz siyah ekran açılıyor
        rom[47] = {MC_WR, WB_ADDR_TX_DATA, 32'h00};  // ctrl: cmd
        rom[48] = {MC_WR, WB_ADDR_TX_DATA, 32'hAF};  // Display ON
        rom[49] = {MC_WR, WB_ADDR_CTRL,    32'h03};
        rom[50] = {MC_POLL, WB_ADDR_STATUS, 32'h0};

        // HELLO imleci: col 44-83, page 3
        rom[51] = {MC_WR, WB_ADDR_TX_DATA, 32'h00};  // ctrl: cmd
        rom[52] = {MC_WR, WB_ADDR_TX_DATA, 32'h21};
        rom[53] = {MC_WR, WB_ADDR_TX_DATA, 32'd44};
        rom[54] = {MC_WR, WB_ADDR_TX_DATA, 32'd83};
        rom[55] = {MC_WR, WB_ADDR_TX_DATA, 32'h22};
        rom[56] = {MC_WR, WB_ADDR_TX_DATA, 32'd3};
        rom[57] = {MC_WR, WB_ADDR_TX_DATA, 32'd3};
        rom[58] = {MC_WR, WB_ADDR_CTRL,    32'h03};
        rom[59] = {MC_POLL, WB_ADDR_STATUS, 32'h0};

        // HELLO yaz — tek 0x40, 40 byte tek transaction
        rom[60] = {MC_TEXT, 8'h0, 32'h0};

        rom[61] = {MC_END, 8'h0, 32'h0};
    end

// ─────────────────────────────────────────────────────────────────────────────
// Sequencer FSM
//
//  MC_CLR Akış Detayı (v4 — tek transaction):
//   FETCH: 0x40 ctrl byte FIFO'ya, clr_remaining=1024, clr_idx=0 → CLR_FILL
//   CLR_FILL: font_rom[0..14] yerine 0x00 pipeline (15 byte). Her push'ta
//             clr_remaining--, clr_idx++. clr_idx==15 → CTRL=0x03 → CLR_STW
//   CLR_STW:  I2C başladı; STATUS oku → CLR_CHK_W
//   CLR_CHK_W→CLR_CHK_S: TX_FULL kontrolü
//     dolu   → tekrar bekle
//     boş+rem>0 → 1 byte 0x00 push → CLR_PUSH_W
//     boş+rem==0 → POLL_WAIT (BUSY bekle)
//   CLR_PUSH_W: push tamamlandı; clr_remaining--
//     rem>0 → STATUS → CLR_CHK_W
//     rem==0 → STATUS → POLL_WAIT
//
//  MC_TEXT Akış Detayı (değişmedi):
//   FETCH: 0x40 ctrl byte FIFO'ya, font_ptr=0 → TEXT_FILL
//   TEXT_FILL: font_rom[0..13] pipeline (14 byte), font_ptr==14 → CTRL=0x03 → TEXT_STW
//   TEXT_STW:  STATUS oku → TEXT_CHK_W
//   TEXT_CHK_W→TEXT_CHK_S: TX_FULL kontrolü
//     dolu → tekrar bekle
//     boş+ptr<40 → 1 byte push → TEXT_PUSH_W
//     boş+ptr==40 → POLL_WAIT
//   TEXT_PUSH_W: font_ptr++; devam veya POLL_WAIT
// ─────────────────────────────────────────────────────────────────────────────
    typedef enum logic [4:0] {
        SEQ_IDLE         = 5'd0,
        SEQ_FETCH        = 5'd1,
        SEQ_WR_WAIT      = 5'd2,
        SEQ_POLL_WAIT    = 5'd3,
        SEQ_POLL_SAMPLE  = 5'd4,
        SEQ_DELAY        = 5'd5,
        SEQ_DONE         = 5'd6,
        SEQ_CLR_FILL     = 5'd7,
        SEQ_CLR_STW      = 5'd8,
        SEQ_CLR_CHK_W    = 5'd9,
        SEQ_CLR_CHK_S    = 5'd10,
        SEQ_CLR_PUSH_W   = 5'd11,
        SEQ_TEXT_FILL    = 5'd12,
        SEQ_TEXT_STW     = 5'd13,
        SEQ_TEXT_CHK_W   = 5'd14,
        SEQ_TEXT_CHK_S   = 5'd15,
        SEQ_TEXT_PUSH_W  = 5'd16
    } seq_state_t;

    seq_state_t  seq_state;
    logic [6:0]  pc;
    logic [31:0] delay_cnt;
    logic [31:0] clr_remaining;
    logic [3:0]  clr_idx;
    logic [5:0]  font_ptr;
    logic        has_error;
    logic [22:0] blink_cnt;

    always_ff @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n) begin
            seq_state     <= SEQ_IDLE;
            pc            <= 7'h0;
            delay_cnt     <= 32'h0;
            clr_remaining <= 32'h0;
            clr_idx       <= 4'h0;
            font_ptr      <= 6'h0;
            has_error     <= 1'b0;
            blink_cnt     <= '0;
            wb_stb_i      <= 1'b0;
            wb_we_i       <= 1'b0;
            wb_adr_i      <= 8'h0;
            wb_dat_i      <= 32'h0;
        end else begin
            wb_stb_i  <= 1'b0;
            wb_we_i   <= 1'b0;
            blink_cnt <= blink_cnt + 1'b1;

            case (seq_state)

                // ── IDLE ──────────────────────────────────────────────────
                SEQ_IDLE: begin
                    pc <= 7'h0; delay_cnt <= 0;
                    clr_remaining <= 0; has_error <= 0; font_ptr <= 0; clr_idx <= 0;
                    if (btn1_pulse) seq_state <= SEQ_FETCH;
                end

                // ── FETCH: ROM komutu oku, ilk execution cycle'ını başlat ─
                SEQ_FETCH: begin
                    case (rom[pc][43:40])

                        MC_WR: begin
                            wb_adr_i  <= rom[pc][39:32];
                            wb_dat_i  <= rom[pc][31:0];
                            wb_we_i   <= 1'b1;
                            wb_stb_i  <= 1'b1;
                            seq_state <= SEQ_WR_WAIT;
                        end

                        MC_POLL: begin
                            wb_adr_i  <= WB_ADDR_STATUS;
                            wb_we_i   <= 1'b0;
                            wb_stb_i  <= 1'b1;
                            seq_state <= SEQ_POLL_WAIT;
                        end

                        MC_DLY: begin
                            delay_cnt <= rom[pc][31:0];
                            pc        <= pc + 7'h1;
                            seq_state <= SEQ_DELAY;
                        end

                        MC_CLR: begin
                            clr_remaining <= rom[pc][31:0];  // 1024
                            clr_idx       <= 4'h0;
                            wb_adr_i      <= WB_ADDR_TX_DATA;
                            wb_dat_i      <= 32'h40;   // data-mode ctrl
                            wb_we_i       <= 1'b1;
                            wb_stb_i      <= 1'b1;
                            seq_state     <= SEQ_CLR_FILL;
                        end

                        MC_TEXT: begin
                            font_ptr  <= 6'h0;
                            wb_adr_i  <= WB_ADDR_TX_DATA;
                            wb_dat_i  <= 32'h40;
                            wb_we_i   <= 1'b1;
                            wb_stb_i  <= 1'b1;
                            seq_state <= SEQ_TEXT_FILL;
                        end

                        MC_END: seq_state <= SEQ_DONE;
                        default: seq_state <= SEQ_DONE;
                    endcase
                end

                SEQ_WR_WAIT: begin
                    if (wb_err_o) has_error <= 1'b1;
                    pc        <= pc + 7'h1;
                    seq_state <= SEQ_FETCH;
                end

                // ── POLL: 2 cycle latency ────────────────────────────────
                SEQ_POLL_WAIT:   seq_state <= SEQ_POLL_SAMPLE;

                SEQ_POLL_SAMPLE: begin
                    if (wb_dat_o[STAT_ACK_ERR_BIT]) has_error <= 1'b1;
                    if (wb_dat_o[STAT_BUSY_BIT]) begin
                        wb_adr_i  <= WB_ADDR_STATUS;
                        wb_we_i   <= 1'b0;
                        wb_stb_i  <= 1'b1;
                        seq_state <= SEQ_POLL_WAIT;
                    end else begin
                        pc        <= pc + 7'h1;
                        seq_state <= SEQ_FETCH;
                    end
                end

                SEQ_DELAY: begin
                    if (delay_cnt == 32'h0) seq_state <= SEQ_FETCH;
                    else delay_cnt <= delay_cnt - 32'h1;
                end

                // ── MC_CLR: Tek transaction, akışlı 0x00 gönderim ────────
                SEQ_CLR_FILL: begin
                    if (clr_idx < 4'd15) begin
                        wb_adr_i      <= WB_ADDR_TX_DATA;
                        wb_dat_i      <= 32'h00;
                        wb_we_i       <= 1'b1;
                        wb_stb_i      <= 1'b1;
                        clr_idx       <= clr_idx + 4'h1;
                        clr_remaining <= clr_remaining - 32'h1;
                    end else begin
                        wb_adr_i  <= WB_ADDR_CTRL;
                        wb_dat_i  <= 32'h03;
                        wb_we_i   <= 1'b1;
                        wb_stb_i  <= 1'b1;
                        seq_state <= SEQ_CLR_STW;
                    end
                end

                SEQ_CLR_STW: begin
                    wb_adr_i  <= WB_ADDR_STATUS;
                    wb_we_i   <= 1'b0;
                    wb_stb_i  <= 1'b1;
                    seq_state <= SEQ_CLR_CHK_W;
                end

                SEQ_CLR_CHK_W: seq_state <= SEQ_CLR_CHK_S;

                SEQ_CLR_CHK_S: begin
                    if (wb_dat_o[STAT_TX_FULL_BIT]) begin
                        wb_adr_i  <= WB_ADDR_STATUS;
                        wb_we_i   <= 1'b0;
                        wb_stb_i  <= 1'b1;
                        seq_state <= SEQ_CLR_CHK_W;
                    end else if (clr_remaining > 0) begin
                        wb_adr_i  <= WB_ADDR_TX_DATA;
                        wb_dat_i  <= 32'h00;
                        wb_we_i   <= 1'b1;
                        wb_stb_i  <= 1'b1;
                        seq_state <= SEQ_CLR_PUSH_W;
                    end else begin
                        wb_adr_i  <= WB_ADDR_STATUS;
                        wb_we_i   <= 1'b0;
                        wb_stb_i  <= 1'b1;
                        seq_state <= SEQ_POLL_WAIT;
                    end
                end

                SEQ_CLR_PUSH_W: begin
                    clr_remaining <= clr_remaining - 32'h1;
                    if ((clr_remaining - 32'h1) > 0) begin
                        wb_adr_i  <= WB_ADDR_STATUS;
                        wb_we_i   <= 1'b0;
                        wb_stb_i  <= 1'b1;
                        seq_state <= SEQ_CLR_CHK_W;
                    end else begin
                        wb_adr_i  <= WB_ADDR_STATUS;
                        wb_we_i   <= 1'b0;
                        wb_stb_i  <= 1'b1;
                        seq_state <= SEQ_POLL_WAIT;
                    end
                end

                // ── MC_TEXT: Font akışlı gönderim ────────────────────────
                SEQ_TEXT_FILL: begin
                    if (font_ptr < 6'd14) begin
                        wb_adr_i  <= WB_ADDR_TX_DATA;
                        wb_dat_i  <= {24'h0, font_rom[font_ptr]};
                        wb_we_i   <= 1'b1;
                        wb_stb_i  <= 1'b1;
                        font_ptr  <= font_ptr + 6'h1;
                    end else begin
                        wb_adr_i  <= WB_ADDR_CTRL;
                        wb_dat_i  <= 32'h03;
                        wb_we_i   <= 1'b1;
                        wb_stb_i  <= 1'b1;
                        seq_state <= SEQ_TEXT_STW;
                    end
                end

                SEQ_TEXT_STW: begin
                    wb_adr_i  <= WB_ADDR_STATUS;
                    wb_we_i   <= 1'b0;
                    wb_stb_i  <= 1'b1;
                    seq_state <= SEQ_TEXT_CHK_W;
                end

                SEQ_TEXT_CHK_W: seq_state <= SEQ_TEXT_CHK_S;

                SEQ_TEXT_CHK_S: begin
                    if (wb_dat_o[STAT_TX_FULL_BIT]) begin
                        wb_adr_i  <= WB_ADDR_STATUS;
                        wb_we_i   <= 1'b0;
                        wb_stb_i  <= 1'b1;
                        seq_state <= SEQ_TEXT_CHK_W;
                    end else if (font_ptr < 6'd40) begin
                        wb_adr_i  <= WB_ADDR_TX_DATA;
                        wb_dat_i  <= {24'h0, font_rom[font_ptr]};
                        wb_we_i   <= 1'b1;
                        wb_stb_i  <= 1'b1;
                        seq_state <= SEQ_TEXT_PUSH_W;
                    end else begin
                        wb_adr_i  <= WB_ADDR_STATUS;
                        wb_we_i   <= 1'b0;
                        wb_stb_i  <= 1'b1;
                        seq_state <= SEQ_POLL_WAIT;
                    end
                end

                SEQ_TEXT_PUSH_W: begin
                    font_ptr <= font_ptr + 6'h1;
                    if ((font_ptr + 6'h1) < 6'd40) begin
                        wb_adr_i  <= WB_ADDR_STATUS;
                        wb_we_i   <= 1'b0;
                        wb_stb_i  <= 1'b1;
                        seq_state <= SEQ_TEXT_CHK_W;
                    end else begin
                        wb_adr_i  <= WB_ADDR_STATUS;
                        wb_we_i   <= 1'b0;
                        wb_stb_i  <= 1'b1;
                        seq_state <= SEQ_POLL_WAIT;
                    end
                end

                SEQ_DONE: ; // Kalıcı; BTN0 sıfırlar

                default: seq_state <= SEQ_IDLE;

            endcase
        end
    end

// ─────────────────────────────────────────────────────────────────────────────
// LED
// ─────────────────────────────────────────────────────────────────────────────
    always_comb begin
        unique case (seq_state)
            SEQ_IDLE: led_o[0] = 1'b0;
            SEQ_DONE: led_o[0] = has_error ? 1'b0 : 1'b1;
            default:  led_o[0] = blink_cnt[22];
        endcase
        led_o[1] = has_error;
    end

endmodule : fpga_wb_ssd1306_top
