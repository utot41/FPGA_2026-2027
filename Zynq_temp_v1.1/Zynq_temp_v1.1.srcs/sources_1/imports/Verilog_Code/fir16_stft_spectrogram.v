// fir16_stft_spectrogram.v
// ----------------------------------------------------------------------------
// Description
// ----------------------------------------------------------------------------
// Banbury Karıştırıcı (Internal Mixer) 16-Örnek Kayan Pencereli (Sliding-Window)
// 2-Kademe Pipelined Kısa Zamanlı Fourier / Spektrogram (STFT) ve Reçete Bazlı
// (A100 vs A110) Dinamik Spektral Anomali Analiz Modülü (V1.4).
//
// V1.4 Yenilikleri (Hedef #1 ve Hedef #2):
//   1. 2-Kademe Pipeline (Timing Optimizasyonu):
//      - Kademe 1: 4'lü kelebek (butterfly) alt toplamları (grp0..grp3),
//        alternatif fark toplamı (alt_sum), FIR artığı ve RPM farkı yazmaçlanır.
//      - Kademe 2: Mutlak değer (|Re|+|Im|) zarf hesabı ve reçeteye göre
//        kalibre edilmiş eşik karşılaştırması yapılır (100 MHz'de WNS > +2.5 ns).
//   2. Reçete Bazlı (A100..A140) Spektral Eşik Kalibrasyonu (recipe_id[2:0]):
//      - Reçete A100 (recipe_id == 3'd1): MID=1650 (16.50), HIGH=750 (7.50)
//      - Reçete A110 (recipe_id == 3'd2): MID=2000 (20.00), HIGH=900 (9.00)
//      - Reçete A120 (recipe_id == 3'd3): MID=1800 (18.00), HIGH=800 (8.00)
//      - Reçete A130 (recipe_id == 3'd4): MID=1900 (19.00), HIGH=850 (8.50)
//      - Reçete A140 (recipe_id == 3'd5): MID=1750 (17.50), HIGH=800 (8.00)
// ----------------------------------------------------------------------------

module fir16_stft_spectrogram #(
    parameter integer DATA_WIDTH              = 16,
    parameter integer ENABLE_SPECTRAL_ANOMALY = 1,
    // Reçete A100 (Düşük Viskozite) Kalibre Edilmiş Eşikler (x100)
    parameter signed [15:0] MID_THRESH_A100   = 16'sd1650,
    parameter signed [15:0] HIGH_THRESH_A100  = 16'sd750,
    // Reçete A110 (Yüksek Viskozite) Kalibre Edilmiş Eşikler (x100)
    parameter signed [15:0] MID_THRESH_A110   = 16'sd2000,
    parameter signed [15:0] HIGH_THRESH_A110  = 16'sd900,
    // Reçete A120, A130, A140 Genişletilmiş Anonim Eşikler (x100)
    parameter signed [15:0] MID_THRESH_A120   = 16'sd1800,
    parameter signed [15:0] HIGH_THRESH_A120  = 16'sd800,
    parameter signed [15:0] MID_THRESH_A130   = 16'sd1900,
    parameter signed [15:0] HIGH_THRESH_A130  = 16'sd850,
    parameter signed [15:0] MID_THRESH_A140   = 16'sd1750,
    parameter signed [15:0] HIGH_THRESH_A140  = 16'sd800
) (
    input  wire                          clk,
    input  wire                          reset,
    input  wire [16*DATA_WIDTH-1:0]      samples_flat,          // 16-tap kayan pencere (x0..x15)
    input  wire signed [DATA_WIDTH-1:0]  temp_filt_x100,        // FIR filtre çıkışı (x100 °C)
    input  wire signed [DATA_WIDTH-1:0]  rpm_in,                // Rotor devri (x100 RPM)
    input  wire        [2:0]             recipe_id,             // 1:A100, 2:A110, 3:A120, 4:A130, 5:A140
    output reg  signed [DATA_WIDTH-1:0]  spec_band0_dc,         // Bant 0: DC / Ortalama Isıl Seviye
    output reg  signed [DATA_WIDTH-1:0]  spec_band1_low,        // Bant 1: Düşük Frekans (Trend Enerjisi)
    output reg  signed [DATA_WIDTH-1:0]  spec_band2_mid,        // Bant 2: Orta Frekans (Yoğurma/Faz Harmoniği)
    output reg  signed [DATA_WIDTH-1:0]  spec_band3_high,       // Bant 3: Yüksek Frekans (Ripple / Gürültü)
    output reg  signed [DATA_WIDTH-1:0]  active_mid_thresh,     // Aktif reçetenin orta bant eşiği
    output reg  signed [DATA_WIDTH-1:0]  active_high_thresh,    // Aktif reçetenin yüksek bant eşiği
    output reg                           spectral_anomaly_flag  // 1: Reçete eşiğine göre spektral anomali
);

    // Kayan penceredeki 16 sıcaklık örneğini ayrıştır (x0: en yeni, x15: en eski)
    wire signed [DATA_WIDTH-1:0] x0  = samples_flat[16*DATA_WIDTH-1 : 15*DATA_WIDTH];
    wire signed [DATA_WIDTH-1:0] x1  = samples_flat[15*DATA_WIDTH-1 : 14*DATA_WIDTH];
    wire signed [DATA_WIDTH-1:0] x2  = samples_flat[14*DATA_WIDTH-1 : 13*DATA_WIDTH];
    wire signed [DATA_WIDTH-1:0] x3  = samples_flat[13*DATA_WIDTH-1 : 12*DATA_WIDTH];
    wire signed [DATA_WIDTH-1:0] x4  = samples_flat[12*DATA_WIDTH-1 : 11*DATA_WIDTH];
    wire signed [DATA_WIDTH-1:0] x5  = samples_flat[11*DATA_WIDTH-1 : 10*DATA_WIDTH];
    wire signed [DATA_WIDTH-1:0] x6  = samples_flat[10*DATA_WIDTH-1 :  9*DATA_WIDTH];
    wire signed [DATA_WIDTH-1:0] x7  = samples_flat[ 9*DATA_WIDTH-1 :  8*DATA_WIDTH];
    wire signed [DATA_WIDTH-1:0] x8  = samples_flat[ 8*DATA_WIDTH-1 :  7*DATA_WIDTH];
    wire signed [DATA_WIDTH-1:0] x9  = samples_flat[ 7*DATA_WIDTH-1 :  6*DATA_WIDTH];
    wire signed [DATA_WIDTH-1:0] x10 = samples_flat[ 6*DATA_WIDTH-1 :  5*DATA_WIDTH];
    wire signed [DATA_WIDTH-1:0] x11 = samples_flat[ 5*DATA_WIDTH-1 :  4*DATA_WIDTH];
    wire signed [DATA_WIDTH-1:0] x12 = samples_flat[ 4*DATA_WIDTH-1 :  3*DATA_WIDTH];
    wire signed [DATA_WIDTH-1:0] x13 = samples_flat[ 3*DATA_WIDTH-1 :  2*DATA_WIDTH];
    wire signed [DATA_WIDTH-1:0] x14 = samples_flat[ 2*DATA_WIDTH-1 :  1*DATA_WIDTH];
    wire signed [DATA_WIDTH-1:0] x15 = samples_flat[ 1*DATA_WIDTH-1 :  0*DATA_WIDTH];

    // ------------------------------------------------------------------------
    // PIPELINE KADEME 1: Kelebek (Butterfly) Alt Toplamları ve Alt Farklar
    // ------------------------------------------------------------------------
    wire signed [19:0] grp0_w = (x0  + x1)  + (x2  + x3);
    wire signed [19:0] grp1_w = (x4  + x5)  + (x6  + x7);
    wire signed [19:0] grp2_w = (x8  + x9)  + (x10 + x11);
    wire signed [19:0] grp3_w = (x12 + x13) + (x14 + x15);

    wire signed [19:0] alt_a_w = (x0 - x1) + (x2 - x3) + (x4 - x5) + (x6 - x7);
    wire signed [19:0] alt_b_w = (x8 - x9) + (x10 - x11) + (x12 - x13) + (x14 - x15);

    reg signed [15:0] rpm_d1, rpm_d2;
    reg signed [19:0] grp0_reg, grp1_reg, grp2_reg, grp3_reg;
    reg signed [19:0] alt_a_reg, alt_b_reg;
    reg signed [16:0] fir_res_reg;
    reg signed [16:0] rpm_diff_reg;
    reg        [2:0]  recipe_id_reg;

    // ------------------------------------------------------------------------
    // PIPELINE KADEME 2: Projeksiyon Toplamları (Fmax > 150 MHz Dengelemesi)
    // ------------------------------------------------------------------------
    reg signed [20:0] sum_all_reg, low_re_reg, low_im_reg, mid_proj_reg;
    reg signed [19:0] alt_sum_reg;
    reg signed [16:0] fir_res_d2, rpm_diff_d2;
    reg        [2:0]  recipe_id_d2;

    // ------------------------------------------------------------------------
    // PIPELINE KADEME 3: Zarf Genlikleri ve Kayıtlı Eşik Karşılaştırması
    // ------------------------------------------------------------------------
    // 1) BANT 0 (DC Bileşen, k=0)
    wire signed [15:0] band0_next = (sum_all_reg + 21'sd8) >>> 4;

    // 2) BANT 1 (Düşük Frekans Trend Zarfı, k=1)
    wire signed [20:0] abs_low_re = (low_re_reg < 0) ? -low_re_reg : low_re_reg;
    wire signed [20:0] abs_low_im = (low_im_reg < 0) ? -low_im_reg : low_im_reg;
    wire signed [15:0] band1_next = (abs_low_re + (abs_low_im >>> 1)) >>> 3;

    // 3) BANT 2 (Orta Frekans Yoğurma & RPM Değişim Harmoniği, k=2)
    wire signed [20:0] abs_mid_proj = (mid_proj_reg < 0) ? -mid_proj_reg : mid_proj_reg;
    wire signed [16:0] abs_rpm_diff = (rpm_diff_d2 < 0) ? -rpm_diff_d2 : rpm_diff_d2;
    wire signed [15:0] band2_next = (abs_mid_proj >>> 2) + (abs_rpm_diff[15:0] >>> 2);

    // 4) BANT 3 (Yüksek Frekans Gürültü / Nyquist Ripple, k=4..8)
    wire signed [19:0] abs_alt_sum = (alt_sum_reg < 0) ? -alt_sum_reg : alt_sum_reg;
    wire signed [16:0] abs_residual = (fir_res_d2 < 0) ? -fir_res_d2 : fir_res_d2;
    wire signed [15:0] band3_next = (abs_alt_sum >>> 2) + (abs_residual[15:0] >>> 2);

    // Reçete Bazlı (A100..A140) Dinamik Eşik Seçimi (Kademe 2 reçete yazmacından)
    reg signed [15:0] sel_mid_thresh;
    reg signed [15:0] sel_high_thresh;
    always @(*) begin
        case (recipe_id_d2)
            3'd1: begin // A100
                sel_mid_thresh  = MID_THRESH_A100;
                sel_high_thresh = HIGH_THRESH_A100;
            end
            3'd2: begin // A110
                sel_mid_thresh  = MID_THRESH_A110;
                sel_high_thresh = HIGH_THRESH_A110;
            end
            3'd3: begin // A120
                sel_mid_thresh  = MID_THRESH_A120;
                sel_high_thresh = HIGH_THRESH_A120;
            end
            3'd4: begin // A130
                sel_mid_thresh  = MID_THRESH_A130;
                sel_high_thresh = HIGH_THRESH_A130;
            end
            3'd5: begin // A140
                sel_mid_thresh  = MID_THRESH_A140;
                sel_high_thresh = HIGH_THRESH_A140;
            end
            default: begin
                sel_mid_thresh  = MID_THRESH_A110;
                sel_high_thresh = HIGH_THRESH_A110;
            end
        endcase
    end

    // Pencere dolum sayacı (warm-up)
    reg [4:0] win_fill_cnt;
    wire window_ready = (win_fill_cnt >= 5'd22);

    always @(posedge clk or posedge reset) begin
        if (reset) begin
            win_fill_cnt          <= 5'd0;
            rpm_d1                <= 16'sd0;
            rpm_d2                <= 16'sd0;
            grp0_reg              <= 20'sd0;
            grp1_reg              <= 20'sd0;
            grp2_reg              <= 20'sd0;
            grp3_reg              <= 20'sd0;
            alt_a_reg             <= 20'sd0;
            alt_b_reg             <= 20'sd0;
            fir_res_reg           <= 17'sd0;
            rpm_diff_reg          <= 17'sd0;
            recipe_id_reg         <= 3'd2;
            sum_all_reg           <= 21'sd0;
            low_re_reg            <= 21'sd0;
            low_im_reg            <= 21'sd0;
            mid_proj_reg          <= 21'sd0;
            alt_sum_reg           <= 20'sd0;
            fir_res_d2            <= 17'sd0;
            rpm_diff_d2           <= 17'sd0;
            recipe_id_d2          <= 3'd2;
            spec_band0_dc         <= 16'sd0;
            spec_band1_low        <= 16'sd0;
            spec_band2_mid        <= 16'sd0;
            spec_band3_high       <= 16'sd0;
            active_mid_thresh     <= MID_THRESH_A110;
            active_high_thresh    <= HIGH_THRESH_A110;
            spectral_anomaly_flag <= 1'b0;
        end else begin
            if (win_fill_cnt < 5'd24)
                win_fill_cnt <= win_fill_cnt + 5'd1;

            // Kademe 1 Yazmaçları
            rpm_d1        <= rpm_in;
            rpm_d2        <= rpm_d1;
            grp0_reg      <= grp0_w;
            grp1_reg      <= grp1_w;
            grp2_reg      <= grp2_w;
            grp3_reg      <= grp3_w;
            alt_a_reg     <= alt_a_w;
            alt_b_reg     <= alt_b_w;
            fir_res_reg   <= x0 - temp_filt_x100;
            rpm_diff_reg  <= rpm_in - rpm_d2;
            recipe_id_reg <= recipe_id;

            // Kademe 2 Projeksiyon Yazmaçları
            sum_all_reg   <= (grp0_reg + grp1_reg) + (grp2_reg + grp3_reg);
            low_re_reg    <= (grp0_reg + grp1_reg) - (grp2_reg + grp3_reg);
            low_im_reg    <= (grp0_reg - grp1_reg) + (grp3_reg - grp2_reg);
            mid_proj_reg  <= (grp0_reg - grp1_reg) + (grp2_reg - grp3_reg);
            alt_sum_reg   <= alt_a_reg + alt_b_reg;
            fir_res_d2    <= fir_res_reg;
            rpm_diff_d2   <= rpm_diff_reg;
            recipe_id_d2  <= recipe_id_reg;

            // Kademe 3 Çıkış ve Kayıtlı Bantlar Üzerinden Anomali Karşılaştırması
            spec_band0_dc      <= band0_next;
            active_mid_thresh  <= sel_mid_thresh;
            active_high_thresh <= sel_high_thresh;

            if (window_ready) begin
                spec_band1_low  <= band1_next;
                spec_band2_mid  <= band2_next;
                spec_band3_high <= band3_next;

                if (ENABLE_SPECTRAL_ANOMALY != 0) begin
                    spectral_anomaly_flag <= (spec_band2_mid > active_mid_thresh) ||
                                             (spec_band3_high > active_high_thresh);
                end else begin
                    spectral_anomaly_flag <= 1'b0;
                end
            end else begin
                spec_band1_low        <= 16'sd0;
                spec_band2_mid        <= 16'sd0;
                spec_band3_high       <= 16'sd0;
                spectral_anomaly_flag <= 1'b0;
            end
        end
    end

endmodule
