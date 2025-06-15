`timescale 100 ns / 100 ps

`include "../pi_corriente.v"

module tb_pi_corriente ();

parameter c_CLOCK_PERIOD_NS = 50;

reg loop_clk = 1'b0;

reg rst_n;
reg enable_ki;
reg  [31:0] iL_ref; // sfix32_En20
reg  [31:0] iL;     // sfix32_En20
wire [20:0] D_feedback;// sfix21_En20

// wire  [24:0] kp;
// wire  [24:0] ki_ts;

pi_corriente DUT(
                .clk(loop_clk),
                .reset_n(rst_n),
                .enable_ki(enable_ki),
                .i_corrienteL_ref(iL_ref),
                .i_corrienteL(iL),
                .o_D_feedback(D_feedback)
                // .kp_i_r(kp),
                // .ki_ts_r(ki_ts)
                );

always #(c_CLOCK_PERIOD_NS/2)loop_clk = ~loop_clk;

initial begin
    rst_n = 1'b1;
    iL_ref = 2*(2**20);
    iL = 0.5*(2**20);
    enable_ki = 1'b1;
    #50;
    rst_n = 1'b0;
    #500;
    rst_n = 1'b1;
    #2500000;
    iL = 2.5*(2**20);
    #2500000;
    rst_n = 1'b1;
    #2500000;
    rst_n = 1'b1;
    #5000000;
    $stop;
end

endmodule

