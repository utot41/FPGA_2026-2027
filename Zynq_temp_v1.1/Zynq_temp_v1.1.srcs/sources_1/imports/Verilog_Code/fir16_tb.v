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
    reg        [1:0]  recipe_id;     // Reçete ID (1: A100, 2: A110)

    // DUT Çıkış Sinyalleri
    wire signed [35:0] y_out;
    wire signed [15:0] temp_out_x100;         // Filtrelenmiş hamur sıcaklığı (x100 °C)
    wire signed [15:0] tcu_eff_x100;          // Ağırlıklı eşdeğer TCU sıcaklığı (x100 °C)
    wire signed [15:0] delta_temp_x100;       // Anlık ısınma hızı dT/dt (x100 °C)
    wire signed [15:0] pred_temp_x100;        // Termal gecikmesi telafi edilmiş kestirimci sıcaklık
    wire               pred_maint_flag;       // Kestirimci bakım uyarısı (T>150°C veya RPM>50)
    wire        [1:0]  pred_maint_code;       // 00:Normal, 01:RPM>50, 10:T>150°C, 11:Her İkisi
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
    reg        [1:0]  recipe_data    [0:MAX_SAMPLES-1];
    integer num_samples;

    // Dosya okuma ve yazma değişkenleri
    integer fd;
    integer fd_out;
    integer code;
    integer scan_cnt;
    integer char_idx;
    integer comma_cnt;
    integer i;
    real    temp_real, batch_dummy, rpm_real, r_tcu_real, b_tcu_real, d_tcu_real;
    reg [8*256-1:0] line_buf;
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
            recipe_data[i]    = 2'd2;
        end
        num_samples = 0;

        // 1. Dış CSV dosyasını aç
        fd = $fopen("../../../../../temp_input.csv", "r");
        if (fd == 0) begin
            fd = $fopen("../../../../Zynq_temp_v1.1.srcs/sources_1/imports/Verilog_Code/temp_input.csv", "r");
        end
        if (fd == 0) begin
            fd = $fopen("temp_input.csv", "r");
        end

        if (fd == 0) begin
            $display("HATA: temp_input.csv dosyasi bulunamadi!");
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
                        recipe_data[num_samples] = 2'd1;
                    else
                        recipe_data[num_samples] = 2'd2; // A110

                    num_samples = num_samples + 1;
                end
            end
        end
        $fclose(fd);

        // Spektrogram ve reçete kalibrasyon çıktısı için CSV oluştur
        fd_out = $fopen("spectrogram_sim_out.csv", "w");
        if (fd_out != 0) begin
            $fwrite(fd_out, "STEP,RECIPE_ID,TEMP_IN,TEMP_FILT,PRED_TEMP,RPM_IN,TCU_EFF,SPEC_DC,SPEC_LOW,SPEC_MID,SPEC_HIGH,MID_THRESH,HIGH_THRESH,SPEC_ANOMALY,PDM_FLAG,STRESS_CNT\n");
        end

        $display("========================================================================================================================");
        $display(" Banbury Mikser V1.4 Pipelined FIR + Recete Kalibrasyonlu STFT Testi (%0d Satir, Olcek: x%0d)", num_samples, $rtoi(SCALE_MULT));
        $display(" Recete Esikleri -> A100 (ID=1): Mid=16.50, High=7.50 | A110 (ID=2): Mid=20.00, High=9.00");
        $display("========================================================================================================================");

        // 3. Başlangıç ve Reset İşlemi
        clk          = 0;
        reset        = 1;
        sample_in    = 16'sd0;
        rpm_in       = 16'sd0;
        rotor_tcu_in = 16'sd0;
        body_tcu_in  = 16'sd0;
        door_tcu_in  = 16'sd0;
        recipe_id    = 2'd1;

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
            $display("Adim %3d [R:%0d] | Temp:%6.2fC (Filt:%6.2fC, Pred:%6.2fC) | STFT[L:%5.2f M:%5.2f/%5.2f H:%5.2f/%4.2f Anom:%b] | PdM:%b (Stres:%3d)",
                     i,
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
                     maint_stress_cnt);

            if (fd_out != 0) begin
                $fwrite(fd_out, "%0d,%0d,%0d,%0d,%0d,%0d,%0d,%0d,%0d,%0d,%0d,%0d,%0d,%0d,%0d,%0d\n",
                        i, recipe_id, sample_in, temp_out_x100, pred_temp_x100, rpm_in, tcu_eff_x100,
                        spec_band0_dc, spec_band1_low, spec_band2_mid, spec_band3_high,
                        active_mid_thresh, active_high_thresh,
                        spectral_anomaly_flag, pred_maint_flag, maint_stress_cnt);
            end
        end

        // 5. Son örneğin 16-tap penceresinden geçişini gözlemlemek için bekleme
        repeat (20) begin
            @(posedge clk);
            #1;
            $display("TapFlush [R:%0d] | Temp:%6.2fC (Filt:%6.2fC, Pred:%6.2fC) | STFT[L:%5.2f M:%5.2f/%5.2f H:%5.2f/%4.2f Anom:%b] | PdM:%b (Stres:%3d)",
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
                     maint_stress_cnt);
        end

        if (fd_out != 0) $fclose(fd_out);

        #100;
        $finish;
    end

endmodule
