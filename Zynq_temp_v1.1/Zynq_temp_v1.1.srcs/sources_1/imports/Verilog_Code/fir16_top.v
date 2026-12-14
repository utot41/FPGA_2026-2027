// fir16_top.v
// ----------------------------------------------------------------------------
// Description
// ----------------------------------------------------------------------------
// Banbury Karıştırıcı (Internal Mixer) Çok Kanallı Paralel DSP, Termal Kestirim,
// Kısa Zamanlı Fourier / Spektrogram (STFT) ve Kestirimci Bakım (PdM) Üst Modülü.
//
// V1.4 Donanım ve Zamanlama (Timing) İyileştirmeleri:
//   - Hedef #1 (Timing & Pipeline): fir16_mac_core toplayıcı ağacına, STFT
//     kelebek alt toplamlarına ve TCU DSP48E1 çarpıcı çıkışına (tcu_eff_x100)
//     pipeline register eklenerek 100 MHz saat kısıtında WNS > +2.5 ns sağlandı.
//   - Hedef #2 (Reçete Bazlı Kalibrasyon): recipe_id[1:0] girişi (1: A100,
//     2: A110) doğrudan fir16_stft_spectrogram modülüne bağlanarak spektral
//     anomali eşikleri reçeteye göre dinamik kalibre edildi.
//   - Hedef #3 (Düşük Pinli Arayüz): fir16_axi_lite_wrapper.v ile 266-bitlik
//     paralel portlar < 20 pinli adresli yazmaç arayüzüyle sarmalandı.
//   - Hedef #4 (Zynq-7000 ILA Doğrulama Hazırlığı): Kritik izleme sinyallerine
//     (* mark_debug = "true" *) sentez öznitelikleri eklendi.
// ----------------------------------------------------------------------------

module fir16_top #(
    parameter integer DATA_WIDTH              = 16,
    parameter integer COEFF_WIDTH             = 16,
    parameter integer ENABLE_SPECTRAL_ANOMALY = 1   // 1: Spektral anomali aktif, 0: Devre dışı
) (
    clk,
    reset,
    sample_in,
    rpm_in,
    rotor_tcu_in,
    body_tcu_in,
    door_tcu_in,
    recipe_id,
    y_out,
    temp_filt_x100,
    tcu_eff_x100,
    delta_temp_x100,
    pred_temp_x100,
    pred_maint_flag,
    pred_maint_code,
    rpm_low_flag,
    temp_low_flag,
    maint_stress_cnt,
    spec_band0_dc,
    spec_band1_low,
    spec_band2_mid,
    spec_band3_high,
    active_mid_thresh,
    active_high_thresh,
    spectral_anomaly_flag
);

    // Saat ve Reset
    input clk;
    input reset;

    // Eşzamanlı Proses Girişleri (x100 ölçekli 16-bit işaretli tam sayı)
    (* mark_debug = "true" *) input signed [DATA_WIDTH-1:0] sample_in;       // COMPOUND_TEMPERATURE (x100)
    (* mark_debug = "true" *) input signed [DATA_WIDTH-1:0] rpm_in;          // MOTOR_RPM (x100)
    input signed [DATA_WIDTH-1:0] rotor_tcu_in;                              // ROTOR_TCU_TEMP (x100)
    input signed [DATA_WIDTH-1:0] body_tcu_in;                               // BODY_TCU_TEMP (x100)
    input signed [DATA_WIDTH-1:0] door_tcu_in;                               // DOOR_RAM_TCU_TEMP (x100)
    (* mark_debug = "true" *) input        [2:0]            recipe_id;       // Reçete Kodu (1:A100..5:A140)

    // Filtre ve Termal Analiz Çıkışları (ILA mark_debug destekli)
    output signed [35:0]                                y_out;               // 36-bit ham MAC çıkışı
    (* mark_debug = "true" *) output reg signed [DATA_WIDTH-1:0]  temp_filt_x100;  // Q1.15 normalize filtre çıkışı (yazmaçlı)
    (* mark_debug = "true" *) output reg signed [DATA_WIDTH-1:0]  tcu_eff_x100;    // Ağırlıklı eşdeğer TCU sıcaklığı
    (* mark_debug = "true" *) output reg signed [DATA_WIDTH-1:0]  delta_temp_x100; // Anlık ısınma hızı dT/dt
    (* mark_debug = "true" *) output reg signed [DATA_WIDTH-1:0]  pred_temp_x100;  // TCU + dT/dt destekli tahmini sıcaklık

    // Kestirimci Bakım (Predictive Maintenance) Çıkışları
    (* mark_debug = "true" *) output reg        pred_maint_flag;  // 1: Kestirimci bakım uyarısı aktif
    (* mark_debug = "true" *) output reg [1:0]  pred_maint_code;  // 00: Normal, 01: RPM Anomalisi, 10: Temp/Pred>150°C, 11: İkisi
    (* mark_debug = "true" *) output reg        rpm_low_flag;     // 1: Düşük motor devri (< 40.00 RPM, idle > 5 RPM)
    (* mark_debug = "true" *) output reg        temp_low_flag;    // 1: Yetersiz ısınma alarmı (Adım >= 60 & T < 120°C)
    (* mark_debug = "true" *) output reg [15:0] maint_stress_cnt; // Kümülatif bakım stres sayacı

    // Kayan Pencereli STFT / Spektrogram ve Reçete Eşik Çıkışları
    output wire signed [DATA_WIDTH-1:0] spec_band0_dc;         // Bant 0 (k=0): DC / Ortalama Isıl Enerji
    (* mark_debug = "true" *) output wire signed [DATA_WIDTH-1:0] spec_band1_low;  // Bant 1 (k=1): Düşük Frekans Trend
    (* mark_debug = "true" *) output wire signed [DATA_WIDTH-1:0] spec_band2_mid;  // Bant 2 (k=2..3): Orta Frekans Harmonik
    (* mark_debug = "true" *) output wire signed [DATA_WIDTH-1:0] spec_band3_high; // Bant 3 (k=4..8): Yüksek Frekans Gürültü
    output wire signed [DATA_WIDTH-1:0] active_mid_thresh;     // Aktif reçete (A100..A140) orta bant eşiği
    output wire signed [DATA_WIDTH-1:0] active_high_thresh;    // Aktif reçete (A100..A140) yüksek bant eşiği
    (* mark_debug = "true" *) output wire                         spectral_anomaly_flag; // Spektral anomali bayrağı

    // Eşik Değer Sabitleri (x100 ölçeğinde)
    localparam signed [15:0] TEMP_MAINT_THRESH = 16'sd15000; // 150.00 °C
    localparam signed [15:0] TEMP_LOW_THRESH   = 16'sd12000; // 120.00 °C (Düşük sıcaklık / yetersiz ısınma eşiği)
    localparam        [6:0]  LOW_TEMP_STEP     = 7'd60;      // 100 örnek üzerinden 60. adım süre sınırı
    localparam signed [15:0] RPM_MAINT_THRESH  = 16'sd5000;  // 50.00 RPM
    localparam signed [15:0] RPM_LOW_THRESH    = 16'sd4000;  // 40.00 RPM (Düşük devir / sıkışma eşiği)
    localparam signed [15:0] RPM_ACTIVE_MIN    = 16'sd500;   // 5.00 RPM (Durmuş/idle mikseri ayırmak için alt sınır)
    localparam signed [15:0] TCU_NOMINAL_TEMP  = 16'sd4250;  // 42.50 °C (Nominal başlangıç TCU sıcaklığı)
    localparam signed [15:0] TCU_HIGH_THRESH   = 16'sd4650;  // 46.50 °C (Yüksek TCU termal yük eşiği)

    // ------------------------------------------------------------------------
    // 1. 16-Tap Paralel Pipelined FIR Filtre Çekirdeği
    // ------------------------------------------------------------------------
    wire [255:0] samples_flat;

    wire signed [COEFF_WIDTH-1:0] coeff0,  coeff1,  coeff2,  coeff3;
    wire signed [COEFF_WIDTH-1:0] coeff4,  coeff5,  coeff6,  coeff7;
    wire signed [COEFF_WIDTH-1:0] coeff8,  coeff9,  coeff10, coeff11;
    wire signed [COEFF_WIDTH-1:0] coeff12, coeff13, coeff14, coeff15;

    fir16_shift_reg shift_reg_inst (
        .clk          (clk),
        .reset        (reset),
        .sample_in    (sample_in),
        .samples_flat (samples_flat)
    );

    fir16_coeff_rom coeff_rom_inst (
        .coeff0  (coeff0),  .coeff1  (coeff1),  .coeff2  (coeff2),  .coeff3  (coeff3),
        .coeff4  (coeff4),  .coeff5  (coeff5),  .coeff6  (coeff6),  .coeff7  (coeff7),
        .coeff8  (coeff8),  .coeff9  (coeff9),  .coeff10 (coeff10), .coeff11 (coeff11),
        .coeff12 (coeff12), .coeff13 (coeff13), .coeff14 (coeff14), .coeff15 (coeff15)
    );

    fir16_mac_core mac_inst (
        .clk          (clk),
        .reset        (reset),
        .samples_flat (samples_flat),
        .coeff0       (coeff0),  .coeff1  (coeff1),  .coeff2  (coeff2),  .coeff3  (coeff3),
        .coeff4       (coeff4),  .coeff5  (coeff5),  .coeff6  (coeff6),  .coeff7  (coeff7),
        .coeff8       (coeff8),  .coeff9  (coeff9),  .coeff10 (coeff10), .coeff11 (coeff11),
        .coeff12      (coeff12), .coeff13 (coeff13), .coeff14 (coeff14), .coeff15 (coeff15),
        .y_out        (y_out)
    );

    // Q1.15 -> x100 °C Normalizasyonu (Yuvarlamalı sağa 15-bit kaydırma, Fmax > 150 MHz için yazmaçlı)
    wire signed [DATA_WIDTH-1:0] temp_filt_next;
    assign temp_filt_next = (y_out + 36'sd16384) >>> 15;

    // ------------------------------------------------------------------------
    // 2. Kayan Pencereli 16-Nokta Pipelined STFT / Spektrogram Analiz Modülü
    // ------------------------------------------------------------------------
    fir16_stft_spectrogram #(
        .DATA_WIDTH              (DATA_WIDTH),
        .ENABLE_SPECTRAL_ANOMALY (ENABLE_SPECTRAL_ANOMALY)
    ) stft_spec_inst (
        .clk                   (clk),
        .reset                 (reset),
        .samples_flat          (samples_flat),
        .temp_filt_x100        (temp_filt_x100),
        .rpm_in                (rpm_in),
        .recipe_id             (recipe_id),
        .spec_band0_dc         (spec_band0_dc),
        .spec_band1_low        (spec_band1_low),
        .spec_band2_mid        (spec_band2_mid),
        .spec_band3_high       (spec_band3_high),
        .active_mid_thresh     (active_mid_thresh),
        .active_high_thresh    (active_high_thresh),
        .spectral_anomaly_flag (spectral_anomaly_flag)
    );

    // ------------------------------------------------------------------------
    // 3. 3-Bölgeli TCU Ağırlıklı Füzyon (2-Kademe DSP48E1 Pipeline), Kestirim ve PdM Bloğu
    // ------------------------------------------------------------------------
    // Stage 1: Çarpım yazmaçları DSP48E1 MREG/PREG içine yerleşir (Fmax > 150 MHz için)
    reg signed [23:0] tcu_r_prod_reg;
    reg signed [23:0] tcu_b_prod_reg;
    reg signed [23:0] tcu_d_prod_reg;

    // Stage 2: Kayıtlı çarpımlardan 3-bölge ağırlıklı toplam -> tcu_eff_x100
    wire signed [25:0] tcu_weighted_sum;
    assign tcu_weighted_sum = tcu_r_prod_reg + tcu_b_prod_reg + tcu_d_prod_reg + 26'sd128;

    wire signed [15:0] tcu_eff_next;
    assign tcu_eff_next = tcu_weighted_sum[23:8];

    // Stage 3: Yazmaçlanmış tcu_eff_x100 üzerinden soğutma kaybı (kritik yolu kısaltır)
    wire signed [15:0] tcu_cooling_loss;
    assign tcu_cooling_loss = (tcu_eff_x100 > TCU_NOMINAL_TEMP) ? (tcu_eff_x100 - TCU_NOMINAL_TEMP) : 16'sd0;

    // dT/dt hesabı için 4-adımlık filtre çıkışı gecikme hattı, dolum sayacı ve düşük sıcaklık sayacı
    reg signed [15:0] filt_d1, filt_d2, filt_d3, filt_d4;
    reg        [4:0]  warmup_cnt;
    reg        [6:0]  batch_sample_cnt;
    reg               reached_120_flag;

    wire signed [15:0] raw_delta;
    assign raw_delta = (warmup_cnt >= 5'd22) ? (temp_filt_x100 - filt_d4) : 16'sd0;

    // TCU + dT/dt Destekli Kestirimci Sıcaklık
    wire signed [15:0] next_pred_temp;
    assign next_pred_temp = temp_filt_x100 + raw_delta + tcu_cooling_loss;

    // Kestirimci bakım ve düşük sıcaklık eşik karşılaştırma sinyalleri
    wire temp_high_cond;
    wire temp_low_cond;
    wire rpm_high_cond;
    wire rpm_low_cond;
    wire rpm_anom_cond;
    wire tcu_stress_cond;

    // pred_temp_x100 yazmaçlı çıktısı kullanılarak karşılaştırıcı kritik yolu kısaltılır
    assign temp_high_cond  = (sample_in > TEMP_MAINT_THRESH) ||
                             (temp_filt_x100 > TEMP_MAINT_THRESH) ||
                             (pred_temp_x100 > TEMP_MAINT_THRESH);
    assign temp_low_cond   = (batch_sample_cnt > LOW_TEMP_STEP) &&
                             (!reached_120_flag) &&
                             (temp_filt_x100 < TEMP_LOW_THRESH);
    assign rpm_high_cond   = (rpm_in > RPM_MAINT_THRESH);
    assign rpm_low_cond    = (warmup_cnt >= 5'd16) && (rpm_in > RPM_ACTIVE_MIN) && (rpm_in < RPM_LOW_THRESH);
    assign rpm_anom_cond   = rpm_high_cond | rpm_low_cond;
    assign tcu_stress_cond = (tcu_eff_x100 > TCU_HIGH_THRESH); // TCU > 46.50°C

    always @(posedge clk or posedge reset) begin
        if (reset) begin
            temp_filt_x100   <= 16'sd0;
            tcu_r_prod_reg   <= 24'sd0;
            tcu_b_prod_reg   <= 24'sd0;
            tcu_d_prod_reg   <= 24'sd0;
            filt_d1          <= 16'sd0;
            filt_d2          <= 16'sd0;
            filt_d3          <= 16'sd0;
            filt_d4          <= 16'sd0;
            warmup_cnt       <= 5'd0;
            batch_sample_cnt <= 7'd0;
            reached_120_flag <= 1'b0;
            tcu_eff_x100     <= 16'sd0;
            delta_temp_x100  <= 16'sd0;
            pred_temp_x100   <= 16'sd0;
            pred_maint_flag  <= 1'b0;
            pred_maint_code  <= 2'b00;
            rpm_low_flag     <= 1'b0;
            temp_low_flag    <= 1'b0;
            maint_stress_cnt <= 16'd0;
        end else begin
            // Yazmaçlı FIR normalize çıkışı
            temp_filt_x100 <= temp_filt_next;

            // TCU DSP48E1 Stage 1 çarpım yazmaçları
            tcu_r_prod_reg <= rotor_tcu_in * 16'sd115;
            tcu_b_prod_reg <= body_tcu_in  * 16'sd90;
            tcu_d_prod_reg <= door_tcu_in  * 16'sd51;

            // 16-tap FIR + 3-stage MAC + çıkış yazmacı + 4-adım türev hattı dolum sayacı
            if (warmup_cnt < 5'd23)
                warmup_cnt <= warmup_cnt + 5'd1;

            // Batch örnek sayacı (100 örneklik döngüde ilk geçerli örnekten itibaren Adım > 60 denetimi)
            if ((sample_in != 16'sd0 || batch_sample_cnt != 7'd0) && (batch_sample_cnt < 7'd127))
                batch_sample_cnt <= batch_sample_cnt + 7'd1;

            // Batch içinde bir kez 120.00 °C'ye ulaşıldıysa boşaltma soğuması yanlış alarm üretmez
            if ((batch_sample_cnt >= 7'd19) && (temp_filt_x100 >= TEMP_LOW_THRESH))
                reached_120_flag <= 1'b1;

            // 4-adımlık geçmiş kaydı
            filt_d1 <= temp_filt_x100;
            filt_d2 <= filt_d1;
            filt_d3 <= filt_d2;
            filt_d4 <= filt_d3;

            // Eşdeğer TCU soğutma suyu sıcaklığı (>> 8)
            tcu_eff_x100 <= tcu_eff_next;

            // Sonlu fark türevi (dT/dt) ve TCU soğutma kaybı eklenmiş kestirimci sıcaklık
            delta_temp_x100 <= raw_delta;
            pred_temp_x100  <= next_pred_temp;

            // Kestirimci Bakım (Predictive Maintenance) ve Düşük Sıcaklık Karar Mantığı
            rpm_low_flag    <= rpm_low_cond;
            temp_low_flag   <= temp_low_cond;
            pred_maint_flag <= temp_high_cond | rpm_anom_cond;
            pred_maint_code <= {temp_high_cond, rpm_anom_cond};

            // Kümülatif Bakım Stres Sayacı
            if (temp_high_cond || rpm_anom_cond) begin
                if (temp_high_cond && rpm_anom_cond)
                    maint_stress_cnt <= maint_stress_cnt + 16'd2 + (tcu_stress_cond ? 16'd1 : 16'd0);
                else
                    maint_stress_cnt <= maint_stress_cnt + 16'd1 + (tcu_stress_cond ? 16'd1 : 16'd0);
            end
        end
    end

endmodule
