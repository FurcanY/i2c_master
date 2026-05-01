`timescale 1ns/1ps
// =============================================================================
// Dosya    : fifo_parametric.sv
// Proje    : I2C Master IP
// Yazar    : Furkan Yıldırım
// Açıklama : Parametrik FWFT (First-Word Fall-Through) FIFO.
//            Asenkron aktif-düşük reset (rst_ni).
//            Valid/Ready handshake arayüzü.
// repo: https://github.com/FurcanY/fifo_parametric
// =============================================================================

module fifo_parametric #(
    parameter int WIDTH = 8,  // Veri genişliği
    parameter int DEPTH = 16  // FIFO derinliği
) (
    input  logic              clk_i,
    input  logic              rst_ni,      // Asenkron aktif-düşük reset
    // Yazma Arayüzü
    input  logic              wr_valid_i,  // Veri yazılmak isteniyor mu?
    output logic              wr_ready_o,  // FIFO yazmaya hazır mı? (!full)
    input  logic [WIDTH-1:0]  din_i,       // Giriş verisi
    // Okuma Arayüzü
    output logic              rd_valid_o,  // FIFO'da geçerli veri var mı? (!empty)
    input  logic              rd_ready_i,  // Dış dünya okumaya hazır mı?
    output logic [WIDTH-1:0]  dout_o,      // Çıkış verisi
    // Durum Sinyalleri
    output logic              full_o,      // Tam dolu
    output logic              empty_o      // Tam boş
);

    // --- Parametre Hesaplamaları ---
    localparam int ADDR_WIDTH = $clog2(DEPTH);

    // --- Bellek Tanımlamaları ---
    logic [WIDTH-1:0] fifo_mem [0:DEPTH-1];

    // --- Pointer Sinyalleri ---
    // Full/Empty ayrımı için 1 bit fazladan (MSB wrap-around tespiti)
    logic [ADDR_WIDTH:0] wr_ptr_q;
    logic [ADDR_WIDTH:0] rd_ptr_q;

    // --- Dahili Kontrol Sinyalleri ---
    logic wr_en;
    logic rd_en;

    // --- Durum Atamaları ---
    // FIFO Boş: Pointerlar tamamen eşit
    assign empty_o    = (wr_ptr_q == rd_ptr_q);
    assign rd_valid_o = !empty_o;

    // FIFO Dolu: MSB farklı, alt bitler eşit
    assign full_o     = (wr_ptr_q[ADDR_WIDTH] != rd_ptr_q[ADDR_WIDTH]) &&
                        (wr_ptr_q[ADDR_WIDTH-1:0] == rd_ptr_q[ADDR_WIDTH-1:0]);
    assign wr_ready_o = !full_o;

    // Handshake: her iki taraf da hazır olmalı
    assign wr_en = wr_valid_i && wr_ready_o;
    assign rd_en = rd_ready_i && rd_valid_o;

    // --- Yazma Operasyonu  ---
    always_ff @(posedge clk_i or negedge rst_ni) begin : fifo_write_block
        if (!rst_ni) begin
            wr_ptr_q <= '0;
        end else if (wr_en) begin
            fifo_mem[wr_ptr_q[ADDR_WIDTH-1:0]] <= din_i;
            wr_ptr_q <= wr_ptr_q + 1'b1;
        end
    end

    // --- Okuma Operasyonu  ---
    always_ff @(posedge clk_i or negedge rst_ni) begin : fifo_read_block
        if (!rst_ni) begin
            rd_ptr_q <= '0;
        end else if (rd_en) begin
            rd_ptr_q <= rd_ptr_q + 1'b1;
        end
    end

    // --- FWFT Çıkış: Veri her zaman hazır bekler ---
    assign dout_o = fifo_mem[rd_ptr_q[ADDR_WIDTH-1:0]];

    // --- Debug ---
    `ifdef FIFO_PARAMETRIC_DEBUG
        always_ff @(posedge clk_i) begin
            $display("[%0t] [FIFO_DEBUG] wr_ptr=%0d rd_ptr=%0d dout=0x%h full=%b empty=%b",
                     $time, wr_ptr_q[ADDR_WIDTH-1:0], rd_ptr_q[ADDR_WIDTH-1:0],
                     dout_o, full_o, empty_o);
        end
    `endif

endmodule : fifo_parametric
