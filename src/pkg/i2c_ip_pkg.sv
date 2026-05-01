// =============================================================================
// Dosya    : i2c_ip_pkg.sv
// Proje    : I2C Master IP
// Yazar    : Furkan Yıldırım
// Açıklama : I2C Master IP için tüm parametre, typedef, enum ve struct
//            tanımlarını içeren paket dosyası.
//            Bu paketi kullanan modüller: i2c_master.sv, i2c_wb_wrapper.sv
// =============================================================================

package i2c_ip_pkg;

    // =========================================================================
    // BÖLÜM 1: Sistem Parametreleri
    // Sentez sırasında override edilebilir sabitler burada tanımlanır.
    // =========================================================================

    // Sistem saat frekansı (Hz) — Timeout ve SCL bölücü hesaplamalarında kullanılır
    parameter int SYS_CLK_HZ       = 50_000_000;   // 50 MHz

    // Desteklenen I2C hız modları
    parameter int I2C_STD_HZ       = 100_000;       // Standard Mode: 100 kHz
    parameter int I2C_FAST_HZ      = 400_000;       // Fast Mode    : 400 kHz

    // SCL bölücü değerleri:
    // SCL üretimi yarım periyot sayacı ile yapılır.
    // SCL_DIV = SYS_CLK_HZ / (2 * SCL_HZ)
    // Yarım periyot: sayaç 0'dan SCL_DIV-1'e sayar, sonra SCL çevrilir.
    parameter int SCL_DIV_STD      = SYS_CLK_HZ / (2 * I2C_STD_HZ);   // 250
    parameter int SCL_DIV_FAST     = SYS_CLK_HZ / (2 * I2C_FAST_HZ);  // 62

    // Maksimum SCL_DIV değeri (parametre genişliği için)
    parameter int SCL_DIV_MAX      = SCL_DIV_STD;   // 250 → 8 bit yeterli
    parameter int SCL_DIV_W        = $clog2(SCL_DIV_MAX + 1); // = 8

    // Timeout: 25 ms @ 50 MHz = 1_250_000 çevrim
    parameter int TIMEOUT_VAL      = (SYS_CLK_HZ / 1000) * 25; // 1_250_000
    parameter int TIMEOUT_W        = $clog2(TIMEOUT_VAL + 1);   // = 21

    // FIFO Derinlikleri
    parameter int TX_FIFO_DEPTH    = 16;
    parameter int RX_FIFO_DEPTH    = 16;
    parameter int DATA_W           = 8;  // I2C veri genişliği

    // =========================================================================
    // BÖLÜM 2: Wishbone Register Haritası
    // CPU bu adreslere Wishbone bus üzerinden erişir.
    // Wishbone adres alanı: 8 adres biti, her register 32-bit genişliğinde
    // =========================================================================

    // Ofset adresleri (byte cinsinden, 4'er artışla — 32-bit hizalı)
    // CTRL Register (RW): Kontrol bitleri
    parameter logic [7:0] WB_ADDR_CTRL     = 8'h00;
    // STATUS Register (RO): Durum bitleri
    parameter logic [7:0] WB_ADDR_STATUS   = 8'h04;
    // PRESCALE Register (RW): SCL bölücü değeri
    parameter logic [7:0] WB_ADDR_PRESCALE = 8'h08;
    // TX_DATA Register (WO): TX FIFO'ya yazma
    parameter logic [7:0] WB_ADDR_TX_DATA  = 8'h0C;
    // RX_DATA Register (RO): RX FIFO'dan okuma
    parameter logic [7:0] WB_ADDR_RX_DATA  = 8'h10;
    // SLAVE_ADDR Register (RW): 7-bit hedef adres
    parameter logic [7:0] WB_ADDR_ADDR     = 8'h14;
    // IRQ_MASK Register (RW): Kesme maskesi
    parameter logic [7:0] WB_ADDR_IRQ_MASK = 8'h18;
    // IRQ_STATUS Register (RW1C): Kesme durumu (1 yazınca temizlenir)
    parameter logic [7:0] WB_ADDR_IRQ_STAT = 8'h1C;

    // =========================================================================
    // BÖLÜM 3: Register Bit Alanları
    // =========================================================================

    // --- CTRL Register Bit Pozisyonları ---
    parameter int CTRL_EN_BIT        = 0;  // [0]    : I2C core aktif
    parameter int CTRL_START_BIT     = 1;  // [1]    : START koşulu başlat (self-clearing)
    parameter int CTRL_STOP_BIT      = 2;  // [2]    : STOP koşulu gönder  (self-clearing)
    parameter int CTRL_RD_NWR_BIT    = 3;  // [3]    : 1=Read, 0=Write
    parameter int CTRL_ACK_BIT       = 4;  // [4]    : Read sırasında 1=ACK, 0=NACK
    parameter int CTRL_SPEED_BIT     = 5;  // [5]    : 1=Fast(400kHz), 0=Std(100kHz)
    parameter int CTRL_IE_BIT        = 6;  // [6]    : Interrupt Enable (global)
    parameter int CTRL_FIFO_CLR_BIT  = 7;  // [7]    : TX+RX FIFO temizle (self-clearing)

    // --- STATUS Register Bit Pozisyonları ---
    parameter int STAT_BUSY_BIT      = 0;  // [0]    : Master meşgul
    parameter int STAT_ACK_ERR_BIT   = 1;  // [1]    : ACK hatası (NACK geldi)
    parameter int STAT_ARB_LOST_BIT  = 2;  // [2]    : Arbitrasyon kaybı
    parameter int STAT_TIMEOUT_BIT   = 3;  // [3]    : Timeout oluştu
    parameter int STAT_TX_FULL_BIT   = 4;  // [4]    : TX FIFO dolu
    parameter int STAT_TX_EMPTY_BIT  = 5;  // [5]    : TX FIFO boş
    parameter int STAT_RX_FULL_BIT   = 6;  // [6]    : RX FIFO dolu
    parameter int STAT_RX_EMPTY_BIT  = 7;  // [7]    : RX FIFO boş
    parameter int STAT_DONE_BIT      = 8;  // [8]    : İşlem tamamlandı (nabız)

    // --- IRQ Bit Pozisyonları (hem IRQ_MASK hem IRQ_STATUS için ortak) ---
    parameter int IRQ_DONE_BIT       = 0;  // İşlem tamamlandı
    parameter int IRQ_ACK_ERR_BIT    = 1;  // ACK hatası
    parameter int IRQ_ARB_LOST_BIT   = 2;  // Arbitrasyon kaybı
    parameter int IRQ_TIMEOUT_BIT    = 3;  // Timeout
    parameter int IRQ_TX_EMPTY_BIT   = 4;  // TX FIFO boşaldı
    parameter int IRQ_RX_FULL_BIT    = 5;  // RX FIFO doldu
    parameter int IRQ_W              = 6;  // Toplam kesme bit sayısı

    // =========================================================================
    // BÖLÜM 4: FSM Durum Enumları
    // =========================================================================

    // I2C Master FSM Durumları
    // one-hot encoding tercih edildi: FPGA LUT kullanımını azaltır,
    // hız-kritik uygulamalar için önerilir.
    typedef enum logic [3:0] {
        ST_IDLE         = 4'd0,  // Bus boşta, yeni komut bekleniyor
        ST_START        = 4'd1,  // START koşulu üretimi (SDA: 1→0, SCL=1)
        ST_ADDR         = 4'd2,  // 7-bit adres + R/W biti seri gönderim
        ST_ADDR_ACK     = 4'd3,  // Adres sonrası slave ACK bekleme
        ST_WRITE        = 4'd4,  // TX FIFO'dan 1 byte seri gönderim
        ST_WRITE_ACK    = 4'd5,  // Write byte sonrası slave ACK bekleme
        ST_READ         = 4'd6,  // Slave'den 1 byte seri alım
        ST_READ_ACK     = 4'd7,  // Read byte sonrası master ACK/NACK gönderimi
        ST_STOP         = 4'd8,  // STOP koşulu üretimi (SDA: 0→1, SCL=1)
        ST_REP_START    = 4'd9,  // Repeated START (STOP olmadan yeni başlangıç)
        ST_TIMEOUT      = 4'd10  // Timeout/hata: bus bırakma ve IDLE'a dönme
    } i2c_state_t;

    // Wishbone FSM Durumları (wrapper için)
    typedef enum logic [1:0] {
        WB_IDLE   = 2'd0,  // Wishbone isteği bekleniyor
        WB_ACK    = 2'd1,  // Tek çevrimlik ACK üretimi
        WB_ERR    = 2'd2   // Geçersiz erişim: hata yanıtı
    } wb_state_t;

    // =========================================================================
    // BÖLÜM 5: Struct Tanımları
    // =========================================================================

    // I2C Kontrol Sinyalleri struct'ı (Master'dan Wrapper'a)
    typedef struct packed {
        logic        en;           // Core aktif
        logic        start;        // START isteği
        logic        stop;         // STOP isteği
        logic        read_nwrite;  // İşlem yönü
        logic        ack_ctrl;     // Read: master ACK=1 / NACK=0
        logic        fast_mode;    // Hız modu
        logic        fifo_clr;     // FIFO temizle
        logic [6:0]  slave_addr;   // Hedef adres
        logic [7:0]  prescale;     // SCL bölücü
    } i2c_ctrl_t;

    // I2C Durum Sinyalleri struct'ı (Master'dan Wrapper'a)
    typedef struct packed {
        logic busy;
        logic ack_error;
        logic arb_lost;
        logic timeout;
        logic done;
        logic tx_full;
        logic tx_empty;
        logic rx_full;
        logic rx_empty;
    } i2c_status_t;

    // Wishbone Arayüz struct'ı
    typedef struct packed {
        logic [31:0] dat_ms;    // Master→Slave veri
        logic [7:0]  adr;       // Adres (byte)
        logic        we;        // Write Enable
        logic        stb;       // Strobe
        logic        cyc;       // Cycle aktif
        logic [3:0]  sel;       // Byte select
    } wb_req_t;

    typedef struct packed {
        logic [31:0] dat_sm;    // Slave→Master veri
        logic        ack;       // Transfer onayı
        logic        err;       // Hata
        logic        stall;     // Pipeline stall (basit implem. için 0)
    } wb_resp_t;

endpackage : i2c_ip_pkg
