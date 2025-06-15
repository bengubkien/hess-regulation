`timescale 1ns / 1ps

module start_tx #(
    parameter CR = 2_500_000
) (
    input clk,
    input rst,
    output [9:0] microsec,
    output [9:0] milis,
    output init_wr
);

  reg [25:0] count = 0;
  reg init_wr_r;
  reg [9:0] microsec_r = 10'd996;
  reg [9:0] milis_r = 10'd999;

  always @(posedge clk) begin

    if (rst) begin
      init_wr_r = 1'b0;
      count = 0;
    end else begin

      init_wr_r = (count == 0) ? 1'b1 : 1'b0;

      count = count + 26'd1;
      if (count == CR) begin
        count = 0;
      end
    end
  end

  always @(posedge clk) begin

    microsec_r = microsec_r + 10'd4;
    if (microsec_r == 1000) begin
      microsec_r = 0;
      milis_r = milis_r + 10'd1;
      if (milis_r == 1000) begin
        milis_r = 0;
      end
    end

  end

  assign init_wr = init_wr_r;
  assign microsec = microsec_r;
  assign milis = milis_r;

endmodule
