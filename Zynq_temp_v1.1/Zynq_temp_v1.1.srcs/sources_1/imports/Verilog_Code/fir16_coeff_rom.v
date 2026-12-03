// fir16_coeff_rom.v
// ----------------------------------------------------------------------------
// Description
// ----------------------------------------------------------------------------
// Constant-coefficient ROM for a 16-tap fixed-point FIR filter.
// Each coefficient is a signed 16-bit value (Q1.15 format).  
// The module outputs all 16 coefficients in parallel, allowing the MAC stage
// to access them simultaneously during convolution.  
//
// The coefficients form a symmetric low-pass FIR kernel, commonly used for
// smoothing / noise reduction / anti-alias filtering.  
// ----------------------------------------------------------------------------

module fir16_coeff_rom (
    coeff0,  coeff1,  coeff2,  coeff3,
    coeff4,  coeff5,  coeff6,  coeff7,
    coeff8,  coeff9,  coeff10, coeff11,
    coeff12, coeff13, coeff14, coeff15
);

    // 16 signed FIR coefficients (Q1.15)
    output signed [15:0] coeff0;
    output signed [15:0] coeff1;
    output signed [15:0] coeff2;
    output signed [15:0] coeff3;
    output signed [15:0] coeff4;
    output signed [15:0] coeff5;
    output signed [15:0] coeff6;
    output signed [15:0] coeff7;
    output signed [15:0] coeff8;
    output signed [15:0] coeff9;
    output signed [15:0] coeff10;
    output signed [15:0] coeff11;
    output signed [15:0] coeff12;
    output signed [15:0] coeff13;
    output signed [15:0] coeff14;
    output signed [15:0] coeff15;

    // ------------------------------------------------------------------------
    // Q1.15 Normalized Symmetric Low-Pass (Hamming Smoothing) FIR Kernel
    // ------------------------------------------------------------------------
    // Sum of all 16 coefficients = 32768 (2^15 -> Unity DC Gain = 1.0 in Q1.15).
    // All coefficients are positive and symmetric (coeff[k] == coeff[15-k]) to
    // prevent negative undershoot/ringing on step temperature transitions while
    // preserving exact temperature scale after >> 15 shift.
    //
    // (Original unnormalized kernel with sum=3806 kept in comments for reference:
    //  -84, -53, 120, 240, 350, 420, 450, 460, 460, 450, 420, 350, 240, 120, -53, -84)
    // ------------------------------------------------------------------------
    assign coeff0  = 16'sd256;
    assign coeff1  = 16'sd560;
    assign coeff2  = 16'sd1088;
    assign coeff3  = 16'sd1744;
    assign coeff4  = 16'sd2432;
    assign coeff5  = 16'sd3056;
    assign coeff6  = 16'sd3504;
    assign coeff7  = 16'sd3744;
    assign coeff8  = 16'sd3744;
    assign coeff9  = 16'sd3504;
    assign coeff10 = 16'sd3056;
    assign coeff11 = 16'sd2432;
    assign coeff12 = 16'sd1744;
    assign coeff13 = 16'sd1088;
    assign coeff14 = 16'sd560;
    assign coeff15 = 16'sd256;

endmodule
