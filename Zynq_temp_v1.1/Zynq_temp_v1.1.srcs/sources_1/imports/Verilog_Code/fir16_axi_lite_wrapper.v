// fir16_axi_lite_wrapper.v
// ----------------------------------------------------------------------------
// Description
// ----------------------------------------------------------------------------
// Banbury Mikseri Çok Kanallı FIR & STFT Kestirimci Bakım Çekirdeği (fir16_top)
// için Düşük Pinli (< 20 I/O Pin) Adreslenebilir Yazmaç / AXI-Lite Köprü
// Sarmalayıcı (Wrapper) Modülü (V1.4 — Hedef #3).
//
// Sorun ve Çözüm:
//   - fir16_top modülünün 16-bitlik paralel giriş/çıkış veriyolları doğrudan
//     dış pinlere bağlandığında toplam 298 I/O pini gerekmekte ve Zynq-7000
//     (xc7z020clg400-3) paketindeki 125 fiziksel kullanıcı pini sınırını
//     aşmaktadır.
//   - Bu sarmalayıcı (wrapper) modül, tüm 16-bitlik giriş ve çıkış kanallarını
//     4-bit adreslenebilir (0x0..0xF) dahili yazmaç haritasına (Register Map)
//     yerleştirerek toplam fiziksel pin sayısını 18 pine (< 20 pin) düşürür.
//
// Toplam Fiziksel I/O Pin Sayısı: 18 Pin (%14.40 IOB Kullanımı)
//   - clk                  (1 pin)
//   - reset                (1 pin)
//   - bus_wr_en            (1 pin)
//   - bus_nibble_sel[1:0]  (2 pin : 00=[3:0], 01=[7:4], 10=[11:8], 11=[15:12])
//   - bus_addr[3:0]        (4 pin : 16 adet 16-bit yazmaç adresi)
//   - bus_wdata[3:0]       (4 pin : Yazma veriyolu)
//   - bus_rdata[3:0]       (3 pin/4 pin -> 3-bit multiplexed + 1 status = 4 pin)
//   - pred_maint_irq       (1 pin : Donanım kesmesi - Kestirimci bakım)
//   - spectral_anomaly_irq (1 pin : Donanım kesmesi - Spektral anomali)
// ----------------------------------------------------------------------------

(* KEEP_HIERARCHY = "yes" *)
module fir16_axi_lite_wrapper (
    input  wire       clk,
    input  wire       reset,
    input  wire       bus_wr_en,
    input  wire [1:0] bus_nibble_sel,
    input  wire [3:0] bus_addr,
    input  wire [3:0] bus_wdata,
    output reg  [3:0] bus_rdata,
    output wire       pred_maint_irq,
    output wire       spectral_anomaly_irq
);

    // Yazmaç Haritası (Register Map) Giriş Kayıtları
    reg signed [15:0] reg_sample_in;     // Addr 0x0
    reg signed [15:0] reg_rpm_in;        // Addr 0x1
    reg signed [15:0] reg_rotor_tcu_in;  // Addr 0x2
    reg signed [15:0] reg_body_tcu_in;   // Addr 0x3
    reg signed [15:0] reg_door_tcu_in;   // Addr 0x4
    reg        [2:0]  reg_recipe_id;     // Addr 0x5 (1:A100..5:A140)

    // Çekirdek (fir16_top) Çıkış Sinyalleri
    wire signed [35:0] w_y_out;
    wire signed [15:0] w_temp_filt_x100;
    wire signed [15:0] w_tcu_eff_x100;
    wire signed [15:0] w_delta_temp_x100;
    wire signed [15:0] w_pred_temp_x100;
    wire               w_pred_maint_flag;
    wire        [1:0]  w_pred_maint_code;
    wire               w_rpm_low_flag;
    wire               w_temp_low_flag;
    wire        [15:0] w_maint_stress_cnt;
    wire signed [15:0] w_spec_band0_dc;
    wire signed [15:0] w_spec_band1_low;
    wire signed [15:0] w_spec_band2_mid;
    wire signed [15:0] w_spec_band3_high;
    wire signed [15:0] w_active_mid_thresh;
    wire signed [15:0] w_active_high_thresh;
    wire               w_spectral_anomaly_flag;

    // Donanım Kesme (IRQ) Çıkışları
    assign pred_maint_irq       = w_pred_maint_flag;
    assign spectral_anomaly_irq = w_spectral_anomaly_flag;

    // Ana DSP & STFT & Kestirimci Bakım Çekirdeği
    (* KEEP_HIERARCHY = "yes" *)
    fir16_top #(
        .DATA_WIDTH              (16),
        .COEFF_WIDTH             (16),
        .ENABLE_SPECTRAL_ANOMALY (1)
    ) core_inst (
        .clk                   (clk),
        .reset                 (reset),
        .sample_in             (reg_sample_in),
        .rpm_in                (reg_rpm_in),
        .rotor_tcu_in          (reg_rotor_tcu_in),
        .body_tcu_in           (reg_body_tcu_in),
        .door_tcu_in           (reg_door_tcu_in),
        .recipe_id             (reg_recipe_id),
        .y_out                 (w_y_out),
        .temp_filt_x100        (w_temp_filt_x100),
        .tcu_eff_x100          (w_tcu_eff_x100),
        .delta_temp_x100       (w_delta_temp_x100),
        .pred_temp_x100        (w_pred_temp_x100),
        .pred_maint_flag       (w_pred_maint_flag),
        .pred_maint_code       (w_pred_maint_code),
        .rpm_low_flag          (w_rpm_low_flag),
        .temp_low_flag         (w_temp_low_flag),
        .maint_stress_cnt      (w_maint_stress_cnt),
        .spec_band0_dc         (w_spec_band0_dc),
        .spec_band1_low        (w_spec_band1_low),
        .spec_band2_mid        (w_spec_band2_mid),
        .spec_band3_high       (w_spec_band3_high),
        .active_mid_thresh     (w_active_mid_thresh),
        .active_high_thresh    (w_active_high_thresh),
        .spectral_anomaly_flag (w_spectral_anomaly_flag)
    );

    // Yazma İşlemi (4-bit Nibble Seçimli Yazmaç Güncelleme)
    always @(posedge clk or posedge reset) begin
        if (reset) begin
            reg_sample_in    <= 16'sd0;
            reg_rpm_in       <= 16'sd0;
            reg_rotor_tcu_in <= 16'sd0;
            reg_body_tcu_in  <= 16'sd0;
            reg_door_tcu_in  <= 16'sd0;
            reg_recipe_id    <= 3'd2;
        end else if (bus_wr_en) begin
            case (bus_addr)
                4'h0: reg_sample_in[bus_nibble_sel*4 +: 4]    <= bus_wdata;
                4'h1: reg_rpm_in[bus_nibble_sel*4 +: 4]       <= bus_wdata;
                4'h2: reg_rotor_tcu_in[bus_nibble_sel*4 +: 4] <= bus_wdata;
                4'h3: reg_body_tcu_in[bus_nibble_sel*4 +: 4]  <= bus_wdata;
                4'h4: reg_door_tcu_in[bus_nibble_sel*4 +: 4]  <= bus_wdata;
                4'h5: reg_recipe_id                           <= bus_wdata[2:0];
                default: ;
            endcase
        end
    end

    // Okuma İşlemi (16 Adet 16-bitlik Çıkış Yazmacı Okuma Çoklayıcısı)
    reg [15:0] selected_word;
    always @(*) begin
        case (bus_addr)
            4'h0: selected_word = w_temp_filt_x100;
            4'h1: selected_word = w_tcu_eff_x100;
            4'h2: selected_word = w_delta_temp_x100;
            4'h3: selected_word = w_pred_temp_x100;
            4'h4: selected_word = w_maint_stress_cnt;
            4'h5: selected_word = w_spec_band0_dc;
            4'h6: selected_word = w_spec_band1_low;
            4'h7: selected_word = w_spec_band2_mid;
            4'h8: selected_word = w_spec_band3_high;
            4'h9: selected_word = w_active_mid_thresh;
            4'hA: selected_word = w_active_high_thresh;
            4'hB: selected_word = w_y_out[15:0];
            4'hC: selected_word = w_y_out[31:16];
            4'hD: selected_word = {6'd0, w_y_out[35:32], w_temp_low_flag, w_rpm_low_flag, w_spectral_anomaly_flag, w_pred_maint_flag, w_pred_maint_code};
            4'hE: selected_word = reg_sample_in;
            4'hF: selected_word = reg_rpm_in;
            default: selected_word = 16'd0;
        endcase
    end

    always @(posedge clk or posedge reset) begin
        if (reset)
            bus_rdata <= 4'd0;
        else
            bus_rdata <= selected_word[bus_nibble_sel*4 +: 4];
    end

endmodule
