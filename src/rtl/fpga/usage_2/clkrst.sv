
/*
FPGA MMLM 12MHz Clock -> 70Mhz Clock 
*/

module clkrst
(
    input  logic    clk_i,      // Ham board clock girişi
    input  logic    btn0,     // Aktif düşük buton reset (FPGA) / direkt reset (SIM)

    output logic    sys_clk,    // Sistem clock (PLL çıkışı veya direkt)
    output logic    sys_rst_n   // Sistem reset (senkronize, aktif düşük)
);




    logic pll_clk_out;
    logic pll_locked;
    logic rst_meta_n;
    logic rst_sync;

    clk_wiz_0 clock_gen (
        .clk_in1  (clk_i      ),
        .reset    (1'b0       ),   
        .locked   (pll_locked ),
        .clk_out1 (sys_clk    )
    );

    // İki aşamalı reset senkronizasyonu:
    //   Buton basılı (rst_ni=0) → anında reset
    //   Buton bırakıldı         → PLL'in kilitlenmesini bekle, sonra açıl
    always_ff @(posedge sys_clk or negedge btn0) begin : reset_sync_ff
        if (!btn0) begin
            rst_meta_n <= 1'b0;
            rst_sync <= 1'b0;
        end else begin
            rst_meta_n <= pll_locked;
            rst_sync <= rst_meta_n;
        end
    end


    // sys_rst_n aktif düşük olduğundan doğrudan atamamak gerekli. yoksa hep reset durumunda kalır.
    assign sys_rst_n = ~rst_sync;


endmodule
