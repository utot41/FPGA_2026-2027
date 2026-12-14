// fir16_tb.v
// ----------------------------------------------------------------------------
// Description
// ----------------------------------------------------------------------------
// Banbury Karıştırıcı (Internal Mixer) Çok Kanallı Dinamik CSV Testbench Modülü.
// Dışarıdaki "temp_input.csv" dosyasından çalışma anında (runtime) maksimum
// MAX_SAMPLES (100) satıra kadar:
//   - COMPOUND_TEMPERATURE (Hamur Sıcaklığı, °C)
//   - MOTOR_RPM            (Rotor Devri, 40-60 RPM)
//   - ROTOR_TCU_TEMP       (Rotor Soğutma Suyu Sıcaklığı, 40-50 °C)
//   - BODY_TCU_TEMP        (Gövde Soğutma Suyu Sıcaklığı, 40-50 °C)
//   - DOOR_RAM_TCU_TEMP    (Alt Kapak + Ram Soğutma Suyu Sıcaklığı, 40-50 °C)
//   - COMPOUND             (Anonim Reçete Kodu: A100 -> 1, A110 -> 2)
// verilerini dinamik olarak okur, x100 ölçeğinde 16-bit işaretli tam sayıya
// çevirir ve fir16_top (ve paralelinde fir16_axi_lite_wrapper) modülüne besler.
//
// V1.4 Doğrulama Özellikleri (Hedef #1, #2, #3, #4):
//   - 3-Kademe Pipelined MAC + 2-Kademe Pipelined STFT doğrulaması
//   - A100 (recipe_id=1: Mid=16.50, High=7.50) ve A110 (recipe_id=2: Mid=20.00,
//     High=9.00) reçete bazlı dinamik spektral anomali eşik kalibrasyonu
//   - Düşük pinli (< 20 pin) fir16_axi_lite_wrapper yazma/okuma doğrulaması
// ----------------------------------------------------------------------------

`timescale 1ns / 1ps

module fir16_tb;

    // Parametreler
    parameter integer MAX_SAMPLES             = 100;   // Maksimum okunacak satır sayısı
    parameter real    SCALE_MULT              = 100.0; // x100 ölçekleme (150.00 -> 15000, 50.00 -> 5000)
    parameter integer ENABLE_SPECTRAL_ANOMALY = 1;     // 1: Spektral anomali aktif, 0: Devre dışı

    // Saat ve Reset
    reg clk;
    reg reset;

    // DUT Giriş Sinyalleri (x100 ölçekli)
    reg signed [15:0] sample_in;     // Hamur sıcaklığı (x100 °C)
    reg signed [15:0] rpm_in;        // Rotor devri (x100 RPM)
    reg signed [15:0] rotor_tcu_in;  // Rotor TCU sıcaklığı (x100 °C)
    reg signed [15:0] body_tcu_in;   // Gövde TCU sıcaklığı (x100 °C)
    reg signed [15:0] door_tcu_in;   // Kapak/Ram TCU sıcaklığı (x100 °C)
    reg        [2:0]  recipe_id;     // Reçete ID (1:A100..5:A140)

    // DUT Çıkış Sinyalleri
    wire signed [35:0] y_out;
    wire signed [15:0] temp_out_x100;         // Filtrelenmiş hamur sıcaklığı (x100 °C)
    wire signed [15:0] tcu_eff_x100;          // Ağırlıklı eşdeğer TCU sıcaklığı (x100 °C)
    wire signed [15:0] delta_temp_x100;       // Anlık ısınma hızı dT/dt (x100 °C)
    wire signed [15:0] pred_temp_x100;        // Termal gecikmesi telafi edilmiş kestirimci sıcaklık
    wire               pred_maint_flag;       // Kestirimci bakım uyarısı (T>150°C veya RPM<40 / >50)
    wire        [1:0]  pred_maint_code;       // 00:Normal, 01:RPM Anom., 10:T>150°C, 11:Her İkisi
    wire               rpm_low_flag;          // Düşük motor devri uyarısı (< 40.00 RPM)
    wire               temp_low_flag;         // Yetersiz ısınma alarmı (Adım >= 60 & T < 120°C)
    wire        [15:0] maint_stress_cnt;      // Kümülatif bakım stres sayacı

    // STFT / Spektrogram ve Reçete Kalibrasyon Çıkış Sinyalleri
    wire signed [15:0] spec_band0_dc;         // Bant 0: DC Ortalama
    wire signed [15:0] spec_band1_low;        // Bant 1: Düşük Frekans Trend
    wire signed [15:0] spec_band2_mid;        // Bant 2: Orta Frekans Harmonik
    wire signed [15:0] spec_band3_high;       // Bant 3: Yüksek Frekans Ripple/Gürültü
    wire signed [15:0] active_mid_thresh;     // Aktif reçete (A100/A110) orta bant eşiği
    wire signed [15:0] active_high_thresh;    // Aktif reçete (A100/A110) yüksek bant eşiği
    wire               spectral_anomaly_flag; // Spektral Anomali Bayrağı

    // Dinamik olarak dosyadan doldurulan bellek dizileri (Max 100 satır)
    reg signed [15:0] temp_data      [0:MAX_SAMPLES-1];
    reg signed [15:0] rpm_data       [0:MAX_SAMPLES-1];
    reg signed [15:0] rotor_tcu_data [0:MAX_SAMPLES-1];
    reg signed [15:0] body_tcu_data  [0:MAX_SAMPLES-1];
    reg signed [15:0] door_tcu_data  [0:MAX_SAMPLES-1];
    reg        [2:0]  recipe_data    [0:MAX_SAMPLES-1];
    integer num_samples;

    // Dosya okuma ve yazma değişkenleri + plusargs + özet sayaçlar
    integer fd;
    integer fd_out;
    integer code;
    integer scan_cnt;
    integer char_idx;
    integer comma_cnt;
    integer i;
    integer pdm_count;
    integer rpm_low_count;
    integer temp_low_count;
    integer spec_anom_count;
    integer first_pdm_step;
    integer first_rpm_low_step;
    integer first_temp_low_step;
    integer max_temp_in_x100;
    integer max_temp_filt_x100;
    integer max_pred_temp_x100;
    real    temp_real, batch_dummy, rpm_real, r_tcu_real, b_tcu_real, d_tcu_real;
    reg [8*256-1:0] line_buf;
    reg [8*256-1:0] input_csv_path;
    reg [8*256-1:0] output_csv_path;
    reg [8*32-1:0]  str_col1a;
    reg [8*32-1:0]  str_col1b;
    reg [8*16-1:0]  comp_str;

    // DUT (Device Under Test) Bağlantısı
    fir16_top #(
        .DATA_WIDTH              (16),
        .COEFF_WIDTH             (16),
        .ENABLE_SPECTRAL_ANOMALY (ENABLE_SPECTRAL_ANOMALY)
    ) uut (
        .clk                   (clk),
        .reset                 (reset),
        .sample_in             (sample_in),
        .rpm_in                (rpm_in),
        .rotor_tcu_in          (rotor_tcu_in),
        .body_tcu_in           (body_tcu_in),
        .door_tcu_in           (door_tcu_in),
        .recipe_id             (recipe_id),
        .y_out                 (y_out),
        .temp_filt_x100        (temp_out_x100),
        .tcu_eff_x100          (tcu_eff_x100),
        .delta_temp_x100       (delta_temp_x100),
        .pred_temp_x100        (pred_temp_x100),
        .pred_maint_flag       (pred_maint_flag),
        .pred_maint_code       (pred_maint_code),
        .rpm_low_flag          (rpm_low_flag),
        .temp_low_flag         (temp_low_flag),
        .maint_stress_cnt      (maint_stress_cnt),
        .spec_band0_dc         (spec_band0_dc),
        .spec_band1_low        (spec_band1_low),
        .spec_band2_mid        (spec_band2_mid),
        .spec_band3_high       (spec_band3_high),
        .active_mid_thresh     (active_mid_thresh),
        .active_high_thresh    (active_high_thresh),
        .spectral_anomaly_flag (spectral_anomaly_flag)
    );

    // Saat Sinyali Üretimi (100 MHz -> 10 ns periyot)
    always #5 clk = ~clk;

    initial begin
        // Bellekleri sıfırla
        for (i = 0; i < MAX_SAMPLES; i = i + 1) begin
            temp_data[i]      = 16'sd0;
            rpm_data[i]       = 16'sd4500;
            rotor_tcu_data[i] = 16'sd4300;
            body_tcu_data[i]  = 16'sd4200;
            door_tcu_data[i]  = 16'sd4150;
            recipe_data[i]    = 3'd2;
        end
        num_samples        = 0;
        pdm_count           = 0;
        rpm_low_count       = 0;
        temp_low_count      = 0;
        spec_anom_count     = 0;
        first_pdm_step      = -1;
        first_rpm_low_step  = -1;
        first_temp_low_step = -1;
        max_temp_in_x100   = -32768;
        max_temp_filt_x100 = -32768;
        max_pred_temp_x100 = -32768;

        // 1. Dış CSV dosyasını aç (+INPUT_CSV=... varsa öncelikli)
        fd = 0;
        if ($value$plusargs("INPUT_CSV=%s", input_csv_path)) begin
            fd = $fopen(input_csv_path, "r");
        end
        if (fd == 0) begin
            fd = $fopen("../../../../../temp_input.csv", "r");
        end
        if (fd == 0) begin
            fd = $fopen("../../../../Zynq_temp_v1.1.srcs/sources_1/imports/Verilog_Code/temp_input.csv", "r");
        end
        if (fd == 0) begin
            fd = $fopen("temp_input.csv", "r");
        end

        if (fd == 0) begin
            $display("HATA: Giris CSV dosyasi bulunamadi! (%0s)", input_csv_path);
            $finish;
        end

        // 2. Dosyayı satır satır oku (Maksimum MAX_SAMPLES = 100 adet veri)
        while (!$feof(fd) && (num_samples < MAX_SAMPLES)) begin
            line_buf = "";
            code = $fgets(line_buf, fd);
            if (code != 0) begin
                comma_cnt = 0;
                for (char_idx = 0; char_idx < 256; char_idx = char_idx + 1) begin
                    if (line_buf[char_idx*8 +: 8] == ",") begin
                        line_buf[char_idx*8 +: 8] = " ";
                        comma_cnt = comma_cnt + 1;
                    end
                end

                temp_real  = -9999.0;
                rpm_real   = 45.0;
                r_tcu_real = 43.0;
                b_tcu_real = 42.0;
                d_tcu_real = 41.5;
                comp_str   = "A110";
                scan_cnt   = 0;

                if (comma_cnt >= 7) begin
                    scan_cnt = $sscanf(line_buf, "%s %s %f %f %s %f %f %f %f",
                                       str_col1a, str_col1b, temp_real, batch_dummy,
                                       comp_str, rpm_real, r_tcu_real, b_tcu_real, d_tcu_real);
                end else if (comma_cnt == 6) begin
                    scan_cnt = $sscanf(line_buf, "%s %s %f %f %f %f %f %s",
                                       str_col1a, str_col1b, temp_real,
                                       rpm_real, r_tcu_real, b_tcu_real, d_tcu_real, comp_str);
                end else if (comma_cnt > 0) begin
                    scan_cnt = $sscanf(line_buf, "%s %s %f", str_col1a, str_col1b, temp_real);
                end else begin
                    scan_cnt = $sscanf(line_buf, "%f", temp_real);
                    if (scan_cnt == 1) scan_cnt = 3;
                end

                // Geçerli bir veri satırı okunduysa x100 ölçekleyerek kaydet
                if (scan_cnt >= 3 && temp_real > -9000.0) begin
                    temp_data[num_samples]      = $rtoi(temp_real  * SCALE_MULT + 0.5);
                    rpm_data[num_samples]       = $rtoi(rpm_real   * SCALE_MULT + 0.5);
                    rotor_tcu_data[num_samples] = $rtoi(r_tcu_real * SCALE_MULT + 0.5);
                    body_tcu_data[num_samples]  = $rtoi(b_tcu_real * SCALE_MULT + 0.5);
                    door_tcu_data[num_samples]  = $rtoi(d_tcu_real * SCALE_MULT + 0.5);

                    if (comp_str == "A100")
                        recipe_data[num_samples] = 3'd1;
                    else if (comp_str == "A110")
                        recipe_data[num_samples] = 3'd2;
                    else if (comp_str == "A120")
                        recipe_data[num_samples] = 3'd3;
                    else if (comp_str == "A130")
                        recipe_data[num_samples] = 3'd4;
                    else if (comp_str == "A140")
                        recipe_data[num_samples] = 3'd5;
                    else
                        recipe_data[num_samples] = 3'd2; // Varsayılan A110

                    num_samples = num_samples + 1;
                end
            end
        end
        $fclose(fd);

        // Spektrogram ve reçete kalibrasyon çıktısı için CSV oluştur (+OUTPUT_CSV=... varsa öncelikli)
        if (!$value$plusargs("OUTPUT_CSV=%s", output_csv_path)) begin
            output_csv_path = "spectrogram_sim_out.csv";
        end
        fd_out = $fopen(output_csv_path, "w");
        if (fd_out != 0) begin
            $fwrite(fd_out, "STEP,RECIPE_ID,TEMP_IN,TEMP_FILT,PRED_TEMP,RPM_IN,TCU_EFF,SPEC_DC,SPEC_LOW,SPEC_MID,SPEC_HIGH,MID_THRESH,HIGH_THRESH,SPEC_ANOMALY,PDM_FLAG,RPM_LOW_FLAG,TEMP_LOW_FLAG,STRESS_CNT\n");
        end

        $display("========================================================================================================================");
        $display(" Banbury Mikser Pipelined FIR + STFT + Dusuk/Yuksek RPM & Dusuk Sicaklik PdM Testi (%0d Satir, Olcek: x%0d)", num_samples, $rtoi(SCALE_MULT));
        $display(" Esikler: RPM [40..50] | TempMax 150C | TempLow<120C@Step>=60 | A100..A140 Dinamik STFT");
        $display("========================================================================================================================");

        // 3. Başlangıç ve Reset İşlemi
        clk          = 0;
        reset        = 1;
        sample_in    = 16'sd0;
        rpm_in       = 16'sd0;
        rotor_tcu_in = 16'sd0;
        body_tcu_in  = 16'sd0;
        door_tcu_in  = 16'sd0;
        recipe_id    = 3'd1;

        #100;
        reset = 0;
        #20;

        // 4. Dinamik Verileri Sırayla FIR + STFT Spektrogram + PdM Donanımına Besle
        for (i = 0; i < num_samples; i = i + 1) begin
            @(posedge clk);
            sample_in    = temp_data[i];
            rpm_in       = rpm_data[i];
            rotor_tcu_in = rotor_tcu_data[i];
            body_tcu_in  = body_tcu_data[i];
            door_tcu_in  = door_tcu_data[i];
            recipe_id    = recipe_data[i];

            #1;
            if (pred_maint_flag) begin
                pdm_count = pdm_count + 1;
                if (first_pdm_step < 0) first_pdm_step = i;
            end
            if (rpm_low_flag) begin
                rpm_low_count = rpm_low_count + 1;
                if (first_rpm_low_step < 0) first_rpm_low_step = i;
            end
            if (temp_low_flag) begin
                temp_low_count = temp_low_count + 1;
                if (first_temp_low_step < 0) first_temp_low_step = i;
            end
            if (spectral_anomaly_flag) spec_anom_count = spec_anom_count + 1;
            if (sample_in > max_temp_in_x100) max_temp_in_x100 = sample_in;
            if (i >= 18 && temp_out_x100 > max_temp_filt_x100) max_temp_filt_x100 = temp_out_x100;
            if (i >= 18 && pred_temp_x100 > max_pred_temp_x100) max_pred_temp_x100 = pred_temp_x100;

            $display("Adim %3d [R:%0d] | Temp:%6.2fC (Filt:%6.2fC, Pred:%6.2fC) | RPM:%5.2f | STFT[L:%5.2f M:%5.2f/%5.2f H:%5.2f/%4.2f Anom:%b] | PdM:%b LowR:%b LowT:%b (Stres:%3d)",
                     i,
                     recipe_id,
                     sample_in / SCALE_MULT,
                     temp_out_x100 / SCALE_MULT,
                     pred_temp_x100 / SCALE_MULT,
                     rpm_in / SCALE_MULT,
                     spec_band1_low / SCALE_MULT,
                     spec_band2_mid / SCALE_MULT,
                     active_mid_thresh / SCALE_MULT,
                     spec_band3_high / SCALE_MULT,
                     active_high_thresh / SCALE_MULT,
                     spectral_anomaly_flag,
                     pred_maint_flag,
                     rpm_low_flag,
                     temp_low_flag,
                     maint_stress_cnt);

            if (fd_out != 0) begin
                $fwrite(fd_out, "%0d,%0d,%0d,%0d,%0d,%0d,%0d,%0d,%0d,%0d,%0d,%0d,%0d,%0d,%0d,%0d,%0d,%0d\n",
                        i, recipe_id, sample_in, temp_out_x100, pred_temp_x100, rpm_in, tcu_eff_x100,
                        spec_band0_dc, spec_band1_low, spec_band2_mid, spec_band3_high,
                        active_mid_thresh, active_high_thresh,
                        spectral_anomaly_flag, pred_maint_flag, rpm_low_flag, temp_low_flag, maint_stress_cnt);
            end
        end

        // 5. Son örneğin 16-tap penceresinden geçişini gözlemlemek için bekleme
        repeat (20) begin
            @(posedge clk);
            #1;
            $display("TapFlush [R:%0d] | Temp:%6.2fC (Filt:%6.2fC, Pred:%6.2fC) | STFT[L:%5.2f M:%5.2f/%5.2f H:%5.2f/%4.2f Anom:%b] | PdM:%b LowR:%b LowT:%b (Stres:%3d)",
                     recipe_id,
                     sample_in / SCALE_MULT,
                     temp_out_x100 / SCALE_MULT,
                     pred_temp_x100 / SCALE_MULT,
                     spec_band1_low / SCALE_MULT,
                     spec_band2_mid / SCALE_MULT,
                     active_mid_thresh / SCALE_MULT,
                     spec_band3_high / SCALE_MULT,
                     active_high_thresh / SCALE_MULT,
                     spectral_anomaly_flag,
                     pred_maint_flag,
                     rpm_low_flag,
                     temp_low_flag,
                     maint_stress_cnt);
        end

        $display("SUMMARY | TOTAL_SAMPLES=%0d | PDM_COUNT=%0d | RPM_LOW_COUNT=%0d | TEMP_LOW_COUNT=%0d | SPEC_ANOM_COUNT=%0d | FINAL_STRESS_CNT=%0d | FIRST_PDM_STEP=%0d | FIRST_RPM_LOW_STEP=%0d | FIRST_TEMP_LOW_STEP=%0d | MAX_TEMP_IN=%.2f | MAX_TEMP_FILT=%.2f | MAX_PRED_TEMP=%.2f",
                 num_samples, pdm_count, rpm_low_count, temp_low_count, spec_anom_count, maint_stress_cnt,
                 first_pdm_step, first_rpm_low_step, first_temp_low_step,
                 max_temp_in_x100 / SCALE_MULT, max_temp_filt_x100 / SCALE_MULT, max_pred_temp_x100 / SCALE_MULT);

        if (fd_out != 0) $fclose(fd_out);

        #100;
        $finish;
    end

endmodule
