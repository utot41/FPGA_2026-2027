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
    (* mark_debug = "true" *) input        [1:0]            recipe_id;       // Reçete Kodu (1: A100, 2: A110)

    // Filtre ve Termal Analiz Çıkışları (ILA mark_debug destekli)
    output signed [35:0]                                y_out;               // 36-bit ham MAC çıkışı
    (* mark_debug = "true" *) output signed [DATA_WIDTH-1:0] temp_filt_x100;      // Q1.15 normalize filtre çıkışı
    (* mark_debug = "true" *) output reg signed [DATA_WIDTH-1:0] tcu_eff_x100;    // Ağırlıklı eşdeğer TCU sıcaklığı
    (* mark_debug = "true" *) output reg signed [DATA_WIDTH-1:0] delta_temp_x100; // Anlık ısınma hızı dT/dt
    (* mark_debug = "true" *) output reg signed [DATA_WIDTH-1:0] pred_temp_x100;  // TCU + dT/dt destekli tahmini sıcaklık

    // Kestirimci Bakım (Predictive Maintenance) Çıkışları
    (* mark_debug = "true" *) output reg        pred_maint_flag;  // 1: Kestirimci bakım uyarısı aktif
    (* mark_debug = "true" *) output reg [1:0]  pred_maint_code;  // 00: Normal, 01: RPM>50, 10: Temp/Pred>150°C, 11: İkisi
    (* mark_debug = "true" *) output reg [15:0] maint_stress_cnt; // Kümülatif bakım stres sayacı

    // Kayan Pencereli STFT / Spektrogram ve Reçete Eşik Çıkışları
    output wire signed [DATA_WIDTH-1:0] spec_band0_dc;         // Bant 0 (k=0): DC / Ortalama Isıl Enerji
    (* mark_debug = "true" *) output wire signed [DATA_WIDTH-1:0] spec_band1_low;  // Bant 1 (k=1): Düşük Frekans Trend
    (* mark_debug = "true" *) output wire signed [DATA_WIDTH-1:0] spec_band2_mid;  // Bant 2 (k=2..3): Orta Frekans Harmonik
    (* mark_debug = "true" *) output wire signed [DATA_WIDTH-1:0] spec_band3_high; // Bant 3 (k=4..8): Yüksek Frekans Gürültü
    output wire signed [DATA_WIDTH-1:0] active_mid_thresh;     // Aktif reçete (A100/A110) orta bant eşiği
    output wire signed [DATA_WIDTH-1:0] active_high_thresh;    // Aktif reçete (A100/A110) yüksek bant eşiği
    (* mark_debug = "true" *) output wire                         spectral_anomaly_flag; // Spektral anomali bayrağı

    // Eşik Değer Sabitleri (x100 ölçeğinde)
    localparam signed [15:0] TEMP_MAINT_THRESH = 16'sd15000; // 150.00 °C
    localparam signed [15:0] RPM_MAINT_THRESH  = 16'sd5000;  // 50.00 RPM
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

    // Q1.15 -> x100 °C Normalizasyonu (Yuvarlamalı sağa 15-bit kaydırma)
    assign temp_filt_x100 = (y_out + 36'sd16384) >>> 15;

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
    // 3. 3-Bölgeli TCU Ağırlıklı Füzyon, TCU Destekli Kestirim ve Bakım Bloğu
    // ------------------------------------------------------------------------
    // Stage 1: DSP48E1 çarpma-toplama çıkışı tcu_eff_x100 yazmacına kaydedilir
    wire signed [31:0] tcu_weighted_sum;
    assign tcu_weighted_sum = (rotor_tcu_in * 32'sd115) +
                              (body_tcu_in  * 32'sd90)  +
                              (door_tcu_in  * 32'sd51)  + 32'sd128;

    wire signed [15:0] tcu_eff_next;
    assign tcu_eff_next = tcu_weighted_sum[23:8];

    // Stage 2: Yazmaçlanmış tcu_eff_x100 üzerinden soğutma kaybı (kritik yolu kısaltır)
    wire signed [15:0] tcu_cooling_loss;
    assign tcu_cooling_loss = (tcu_eff_x100 > TCU_NOMINAL_TEMP) ? (tcu_eff_x100 - TCU_NOMINAL_TEMP) : 16'sd0;

    // dT/dt hesabı için 4-adımlık filtre çıkışı gecikme hattı ve 16-tap dolum sayacı
    reg signed [15:0] filt_d1, filt_d2, filt_d3, filt_d4;
    reg        [4:0]  warmup_cnt;

    wire signed [15:0] raw_delta;
    assign raw_delta = (warmup_cnt >= 5'd21) ? (temp_filt_x100 - filt_d4) : 16'sd0;

    // TCU + dT/dt Destekli Kestirimci Sıcaklık
    wire signed [15:0] next_pred_temp;
    assign next_pred_temp = temp_filt_x100 + raw_delta + tcu_cooling_loss;

    // Kestirimci bakım eşik karşılaştırma sinyalleri
    wire temp_high_cond;
    wire rpm_high_cond;
    wire tcu_stress_cond;

    assign temp_high_cond  = (sample_in > TEMP_MAINT_THRESH) ||
                             (temp_filt_x100 > TEMP_MAINT_THRESH) ||
                             (next_pred_temp > TEMP_MAINT_THRESH);
    assign rpm_high_cond   = (rpm_in > RPM_MAINT_THRESH);
    assign tcu_stress_cond = (tcu_eff_x100 > TCU_HIGH_THRESH); // TCU > 46.50°C

    always @(posedge clk or posedge reset) begin
        if (reset) begin
            filt_d1          <= 16'sd0;
            filt_d2          <= 16'sd0;
            filt_d3          <= 16'sd0;
            filt_d4          <= 16'sd0;
            warmup_cnt       <= 5'd0;
            tcu_eff_x100     <= 16'sd0;
            delta_temp_x100  <= 16'sd0;
            pred_temp_x100   <= 16'sd0;
            pred_maint_flag  <= 1'b0;
            pred_maint_code  <= 2'b00;
            maint_stress_cnt <= 16'd0;
        end else begin
            // 16-tap FIR + 3-stage MAC + 4-adım türev hattı dolum sayacı
            if (warmup_cnt < 5'd22)
                warmup_cnt <= warmup_cnt + 5'd1;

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

            // Kestirimci Bakım (Predictive Maintenance) Karar Mantığı
            pred_maint_flag <= temp_high_cond | rpm_high_cond;
            pred_maint_code <= {temp_high_cond, rpm_high_cond};

            // Kümülatif Bakım Stres Sayacı
            if (temp_high_cond || rpm_high_cond) begin
                if (temp_high_cond && rpm_high_cond)
                    maint_stress_cnt <= maint_stress_cnt + 16'd2 + (tcu_stress_cond ? 16'd1 : 16'd0);
                else
                    maint_stress_cnt <= maint_stress_cnt + 16'd1 + (tcu_stress_cond ? 16'd1 : 16'd0);
            end
        end
    end

endmodule
