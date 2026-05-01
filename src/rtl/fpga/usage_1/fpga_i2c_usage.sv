// =============================================================================
// Dosya    : fpga_i2c_usage.sv
// Modül    : fpga_i2c_usage
// Açıklama : SSD1306 OLED ekran üzerinde sayıcı uygulaması. (Cmod A7)
//            12MHz saat ile I2C (100kHz) Master IP üzerinden ekranı
//            init eder, temizler ve 000-999 arası sayacı çalıştırır.
// =============================================================================

`timescale 1ns/1ps

module fpga_i2c_usage (
    input  logic sysclk,     // 12 MHz oscillator
    input  logic btn0,       // Asenkron reset (Active High on Cmod)
    output logic [1:0] led_o,  // LED durum göstergesi
    inout  logic pio10,      // I2C SCL
    inout  logic pio11       // I2C SDA
);

    // =========================================================================
    // I2C Pin Tristate Buffer Atamaları (Xilinx IOBUF)
    // =========================================================================
    logic i2c_scl_oe, i2c_sda_oe;
    logic i2c_scl_in, i2c_sda_in;

    IOBUF iobuf_scl (
        .O  (i2c_scl_in),
        .IO (pio10),
        .I  (1'b0),
        .T  (i2c_scl_oe)
    );

    IOBUF iobuf_sda (
        .O  (i2c_sda_in),
        .IO (pio11),
        .I  (1'b0),
        .T  (i2c_sda_oe)
    );

    // =========================================================================
    // Donanım Debug (LED Bypass)
    // =========================================================================
    // LED0 (L3): Ekrana başarıyla ulaşıldı (ACK alındı, Hata Yok)
    // LED1 (A16): Ekran bizi reddetti veya kablo kopuk (NACK hatası)
    assign led_o[0] = ~ack_error;
    assign led_o[1] = ack_error;

    logic rst_n;
    assign rst_n = ~btn0; // Butona basılmadığında 1, basıldığında 0.

    // =========================================================================
    // I2C Master IP Örneği
    // =========================================================================
    logic       i2c_start, i2c_stop;
    logic [7:0] tx_data;
    logic       tx_valid, tx_ready;
    logic       i2c_busy, i2c_done;
    logic       ack_error;

    i2c_master #(
        .SYS_CLK_HZ(12_000_000),
        .TX_FIFO_DEPTH(16)
    ) u_i2c (
        .clk_i          (sysclk),
        .rst_ni         (rst_n),
        .prescale_i     (8'd60), // 100 kHz (12M / (2 * 100k) = 60)
        .en_i           (1'b1),
        .start_i        (i2c_start),
        .stop_i         (i2c_stop),
        .read_nwrite_i  (1'b0),     // Sadece write modu
        .ack_ctrl_i     (1'b0),
        .addr_i         (7'h3C),    // SSD1306 Adresi (Orjinal)
        .fifo_clr_i     (1'b0),
        .tx_data_i      (tx_data),
        .tx_valid_i     (tx_valid),
        .tx_ready_o     (tx_ready),
        .rx_ready_i     (1'b0),
        
        .busy_o         (i2c_busy),
        .done_o         (i2c_done),
        .ack_error_o    (ack_error),
        .scl_in_i       (i2c_scl_in),
        .sda_in_i       (i2c_sda_in),
        .scl_oe_o       (i2c_scl_oe),
        .sda_oe_o       (i2c_sda_oe)
        // Diğer çıkışlar boş bırakıldı
    );

    // =========================================================================
    // SSD1306 Başlatma (Init) ROM'u
    // =========================================================================
    logic [7:0] init_rom [0:31];
    initial begin
        init_rom[0]  = 8'h00; // Data/Cmd byte: (0x00 = komut akışı)
        init_rom[1]  = 8'hAE; // Display OFF
        init_rom[2]  = 8'hD5; init_rom[3] = 8'h80; // Clock Div
        init_rom[4]  = 8'hA8; init_rom[5] = 8'h3F; // Mux Ratio
        init_rom[6]  = 8'hD3; init_rom[7] = 8'h00; // Display Offset
        init_rom[8]  = 8'h40; // Start Line
        init_rom[9]  = 8'h8D; init_rom[10]= 8'h14; // Charge Pump
        init_rom[11] = 8'h20; init_rom[12]= 8'h00; // Memory Mode (Horizontal)
        init_rom[13] = 8'hA1; // Segment Remap
        init_rom[14] = 8'hC8; // COM Scan Dec
        init_rom[15] = 8'hDA; init_rom[16]= 8'h12; // COM Pins
        init_rom[17] = 8'h81; init_rom[18]= 8'hCF; // Contrast
        init_rom[19] = 8'hD9; init_rom[20]= 8'hF1; // Precharge
        init_rom[21] = 8'hDB; init_rom[22]= 8'h40; // VCOMH
        init_rom[23] = 8'hA4; // All On Resume
        init_rom[24] = 8'hA6; // Normal Display
        init_rom[25] = 8'hAF; // Display ON
        init_rom[26] = 8'h22; init_rom[27]= 8'h00; init_rom[28]= 8'h07; // Set Page Address 0-7
        init_rom[29] = 8'h21; init_rom[30]= 8'h00; init_rom[31]= 8'h7F; // Set Column Address 0-127 (sol üst)
    end

    // =========================================================================
    // 8x8 Rakam Fontu (0-9)
    // =========================================================================
    logic [7:0] num_font [0:9][0:7];
    initial begin
        // 0
        num_font[0][0]=8'h00; num_font[0][1]=8'h3E; num_font[0][2]=8'h51; num_font[0][3]=8'h49; num_font[0][4]=8'h45; num_font[0][5]=8'h3E; num_font[0][6]=8'h00; num_font[0][7]=8'h00;
        // 1
        num_font[1][0]=8'h00; num_font[1][1]=8'h00; num_font[1][2]=8'h42; num_font[1][3]=8'h7F; num_font[1][4]=8'h40; num_font[1][5]=8'h00; num_font[1][6]=8'h00; num_font[1][7]=8'h00;
        // 2
        num_font[2][0]=8'h00; num_font[2][1]=8'h42; num_font[2][2]=8'h61; num_font[2][3]=8'h51; num_font[2][4]=8'h49; num_font[2][5]=8'h46; num_font[2][6]=8'h00; num_font[2][7]=8'h00;
        // 3
        num_font[3][0]=8'h00; num_font[3][1]=8'h21; num_font[3][2]=8'h41; num_font[3][3]=8'h45; num_font[3][4]=8'h4B; num_font[3][5]=8'h31; num_font[3][6]=8'h00; num_font[3][7]=8'h00;
        // 4
        num_font[4][0]=8'h00; num_font[4][1]=8'h18; num_font[4][2]=8'h14; num_font[4][3]=8'h12; num_font[4][4]=8'h7F; num_font[4][5]=8'h10; num_font[4][6]=8'h00; num_font[4][7]=8'h00;
        // 5
        num_font[5][0]=8'h00; num_font[5][1]=8'h27; num_font[5][2]=8'h45; num_font[5][3]=8'h45; num_font[5][4]=8'h45; num_font[5][5]=8'h39; num_font[5][6]=8'h00; num_font[5][7]=8'h00;
        // 6
        num_font[6][0]=8'h00; num_font[6][1]=8'h3C; num_font[6][2]=8'h4A; num_font[6][3]=8'h49; num_font[6][4]=8'h49; num_font[6][5]=8'h30; num_font[6][6]=8'h00; num_font[6][7]=8'h00;
        // 7
        num_font[7][0]=8'h00; num_font[7][1]=8'h01; num_font[7][2]=8'h71; num_font[7][3]=8'h09; num_font[7][4]=8'h05; num_font[7][5]=8'h03; num_font[7][6]=8'h00; num_font[7][7]=8'h00;
        // 8
        num_font[8][0]=8'h00; num_font[8][1]=8'h36; num_font[8][2]=8'h49; num_font[8][3]=8'h49; num_font[8][4]=8'h49; num_font[8][5]=8'h36; num_font[8][6]=8'h00; num_font[8][7]=8'h00;
        // 9
        num_font[9][0]=8'h00; num_font[9][1]=8'h06; num_font[9][2]=8'h49; num_font[9][3]=8'h49; num_font[9][4]=8'h29; num_font[9][5]=8'h1E; num_font[9][6]=8'h00; num_font[9][7]=8'h00;
    end

    // =========================================================================
    // Ana Kontrol Durum Makinesi
    // =========================================================================
    typedef enum logic [3:0] {
        M_BOOT_WAIT,
        M_INIT,
        M_PRE_CLEAR,
        M_CLEAR,
        M_WAIT_TIMER,
        M_UPDATE_COL,
        M_DRAW_DATA
    } macro_state_t;
    macro_state_t m_state;

    // Alt I2C Gönderici FSM
    typedef enum logic [2:0] {
        S_IDLE,
        S_START,
        S_WAIT_BUSY,
        S_FEED,
        S_STOP,
        S_WAIT_DONE
    } sub_state_t;
    sub_state_t s_state;

    logic [31:0] delay_cnt;
    logic [15:0] byte_idx;
    logic [15:0] total_bytes;

    logic [3:0] digit_100;
    logic [3:0] digit_10;
    logic [3:0] digit_1;

    logic [7:0] current_tx_data;

    // Alt FSM için gerekli bitiş sinyali
    logic sub_done;

    // Veriyi getiren lojik kombinasyonel (0 cycle lag)
    always_comb begin
        case (m_state)
            M_INIT: begin
                current_tx_data = init_rom[byte_idx];
            end
            M_PRE_CLEAR: begin
                if (byte_idx == 0) current_tx_data = 8'h00; // Komut
                else if (byte_idx == 1) current_tx_data = 8'h21; // Set Column Address
                else if (byte_idx == 2) current_tx_data = 8'h00; // Start = 0
                else if (byte_idx == 3) current_tx_data = 8'h7F; // End = 127
                else if (byte_idx == 4) current_tx_data = 8'h22; // Set Page Address
                else if (byte_idx == 5) current_tx_data = 8'h00; // Start Page 0
                else current_tx_data = 8'h07;                    // End Page 7
            end
            M_CLEAR: begin
                if (byte_idx == 0) current_tx_data = 8'h40; // Data stream
                else current_tx_data = 8'h00;               // 0x00 ile temizle
            end
            M_UPDATE_COL: begin
                if (byte_idx == 0) current_tx_data = 8'h00; // Komut
                else if (byte_idx == 1) current_tx_data = 8'h21; // Set Column Address
                else if (byte_idx == 2) current_tx_data = 8'd52; // Start = 52
                else if (byte_idx == 3) current_tx_data = 8'd75; // End = 75
                else if (byte_idx == 4) current_tx_data = 8'h22; // Set Page Address
                else if (byte_idx == 5) current_tx_data = 8'h03; // Start Page 3 (Ortala)
                else current_tx_data = 8'h03;                    // End Page 3
            end
            M_DRAW_DATA: begin
                if (byte_idx == 0) current_tx_data = 8'h40; // Data stream
                else if (byte_idx >= 1 && byte_idx <= 8)
                    current_tx_data = num_font[digit_100][byte_idx - 1]; // Yüzler Hanesi
                else if (byte_idx >= 9 && byte_idx <= 16)
                    current_tx_data = num_font[digit_10][byte_idx - 9];  // Onlar Hanesi
                else if (byte_idx >= 17 && byte_idx <= 24)
                    current_tx_data = num_font[digit_1][byte_idx - 17];  // Birler Hanesi
                else
                    current_tx_data = 8'h00;
            end
            default: current_tx_data = 8'h00;
        endcase
    end

    always_ff @(posedge sysclk or negedge rst_n) begin
        if (!rst_n) begin
            m_state   <= M_BOOT_WAIT;
            s_state   <= S_IDLE;
            delay_cnt <= 0;
            byte_idx  <= 0;
            digit_100 <= 0;
            digit_10  <= 0;
            digit_1   <= 0;
            i2c_start <= 0;
            i2c_stop  <= 0;
            tx_valid  <= 0;
            tx_data   <= 0;
            sub_done  <= 0;
        end else begin
            i2c_start <= 0;
            i2c_stop  <= 0;
            tx_valid  <= 0;
            sub_done  <= 0;

            // Alt I2C Veri Pompası (Mevcut m_state talebine göre çalışır)
            case (s_state)
                S_IDLE: begin
                    if (total_bytes > 0) begin
                        s_state   <= S_START;
                        byte_idx  <= 0;
                    end
                end
                S_START: begin
                    i2c_start <= 1;
                    s_state   <= S_WAIT_BUSY;
                end
                S_WAIT_BUSY: begin
                    if (i2c_busy) begin // Master komutu aldı
                        s_state <= S_FEED;
                    end
                end
                S_FEED: begin
                    if (byte_idx < total_bytes) begin
                        if (tx_ready && !tx_valid) begin
                            tx_data <= current_tx_data;
                            tx_valid <= 1;
                            byte_idx <= byte_idx + 1;
                        end
                    end else begin
                        // Tüm FIFO push işlemleri bitti, I2C Master'ın FIFO'yu okuyup
                        // kurutmasını ve otomatik olarak STOP atmasını bekle.
                        s_state <= S_WAIT_DONE;
                    end
                end
                S_STOP: begin
                    i2c_stop <= 1;
                    s_state  <= S_WAIT_DONE;
                end
                S_WAIT_DONE: begin
                    if (!i2c_busy) begin // Stop işlemi tamamlanıp boşa çıkınca
                        sub_done <= 1;
                        s_state  <= S_IDLE;
                    end
                end
            endcase

            // Veriler artık always_comb ile (current_tx_data üzerinden) hazır sağlanıyor.

            // Ana Durum Makinesi
            case (m_state)
                M_BOOT_WAIT: begin
                    // Ekranın beslemesi için 5 milyon cycle ~ 0.4s bekle
                    if (delay_cnt < 32'd5_000_000) begin
                        delay_cnt <= delay_cnt + 1;
                        total_bytes <= 0;
                    end else begin
                        m_state <= M_INIT;
                        total_bytes <= 16'd32; // 32 byte initialization
                        delay_cnt <= 0;
                    end
                end

                M_INIT: begin
                    if (sub_done) begin
                        m_state <= M_PRE_CLEAR;
                        total_bytes <= 16'd7;  // 1 cmd byte + 6 bytes page/col settings
                    end
                end

                M_PRE_CLEAR: begin
                    if (sub_done) begin
                        m_state <= M_CLEAR;
                        total_bytes <= 16'd1025; // 1 cmd + 1024 data (0x00) (Tüm ekranı siyah yap)
                    end
                end

                M_CLEAR: begin
                    if (sub_done) begin
                        // Başlangıç beklemesine geç ve sayacı 000 olarak çiz
                        m_state <= M_WAIT_TIMER;
                        total_bytes <= 0;
                        delay_cnt <= 0; 
                    end
                end

                M_WAIT_TIMER: begin
                    // 12MHz'de 0.2 sn = 2_400_000 çevrim
                    if (delay_cnt < 32'd2_400_000) begin
                        delay_cnt <= delay_cnt + 1;
                        total_bytes <= 0;
                    end else begin
                        delay_cnt <= 0;
                        // Sayacı Güncelle
                        if (digit_1 == 9) begin
                            digit_1 <= 0;
                            if (digit_10 == 9) begin
                                digit_10 <= 0;
                                if (digit_100 == 9) digit_100 <= 0;
                                else digit_100 <= digit_100 + 1;
                            end else begin
                                digit_10 <= digit_10 + 1;
                            end
                        end else begin
                            digit_1 <= digit_1 + 1;
                        end

                        m_state <= M_UPDATE_COL;
                        total_bytes <= 16'd7; // 1 cmds + 6 bytes page/col setup
                    end
                end

                M_UPDATE_COL: begin
                    if (sub_done) begin
                        m_state <= M_DRAW_DATA;
                        total_bytes <= 16'd25; // 1 byte kontrol + 3*8=24 byte hane verisi
                    end
                end

                M_DRAW_DATA: begin
                    if (sub_done) begin
                        m_state <= M_WAIT_TIMER; // Bir sonraki döngüye geç
                        total_bytes <= 0;
                    end
                end

            endcase
        end
    end

endmodule
