// =============================================================================
// osr_field_v4.v -- Phase 3.10 general-purpose OUT field extraction
//
// The serial OUT path does not use this module. Per-bit masks are monotonic
// comparisons, not variable shifts followed by subtractors; the remaining
// word shift shares one barrel using bit reversal for left shifts.
// Count encodings, invalid-width behavior, and right-aligned results match
// the original Phase 3.9 equations exactly.
// =============================================================================
`timescale 1ns/1ps
module osr_field_v4 (
    input wire [31:0] osr_value,
    input wire [5:0] bits_left, bit_count,
    input wire shift_dir,
    output wire [31:0] extracted_field, rem_data,
    output wire [5:0] rem_width
);
    wire [31:0] field_mask, valid_mask, msb_mask;
    genvar k;
    generate for(k=0;k<32;k=k+1) begin : g_masks
        assign field_mask[k] = bit_count > k;
        assign valid_mask[k] = bits_left > k;
        assign msb_mask[k] = bits_left <= 6'd32 && bits_left > (31-k);
    end endgenerate
    wire [31:0] lsb_field = osr_value & valid_mask & field_mask;
    wire [31:0] msb_field = (osr_value & msb_mask) >> (bit_count >= 6'd32 ? 6'd0 : 6'd32-bit_count);
    assign extracted_field = shift_dir ? lsb_field : msb_field;
    assign rem_width = bits_left > bit_count ? bits_left - bit_count : 6'd0;
    wire [31:0] reversed, removed_l;
    wire [31:0] removed = (shift_dir ? osr_value : reversed) >> bit_count;
    genvar i;
    generate for(i=0;i<32;i=i+1) begin : g_rev
        assign reversed[i] = osr_value[31-i];
        assign removed_l[i] = removed[31-i];
    end endgenerate
    wire [31:0] rem_l = removed_l >> (6'd32-rem_width);
    assign rem_data = rem_width == 6'd0 ? 32'd0 : (shift_dir ? removed : rem_l);
endmodule
