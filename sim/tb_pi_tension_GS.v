`timescale 100 ns / 100 ps

`include "../Kp.v"
`include "../Ki.v"
`include "../pi_tension_GS.v"

module tb_pi_tension_GS ();

parameter c_CLOCK_PERIOD_NS = 50;

reg loop_clk = 1'b0;

reg rst_n;
reg enable_GS;
reg  [31:0] i_Vbus_ref; // sfix32_En20
reg  [31:0] i_Vbus;     // sfix32_En20
reg  [31:0] i_iL_GS;    // sfix32_En20
wire [31:0] iL_ref;     // sfix32_En20

// wire  [31:0] kp;
// wire  [31:0] ki;
// wire  [24:0] Ts;

pi_tension_GS DUT
          (.clk(loop_clk),
           .reset_n(rst_n),
           .enable_GS(enable_GS),
           .i_Vbus_ref(i_Vbus_ref),    // sfix32_En20
           .i_Vbus(i_Vbus),            // sfix32_En20
           .i_iL_GS(i_iL_GS),          // sfix32_En20
           .o_pi(iL_ref)
        //    .kp_r(kp),
        //    .ki_r(ki),
        //    .Ts_r(Ts)
           );             // sfix32_En20

always #(c_CLOCK_PERIOD_NS/2)loop_clk = ~loop_clk;

initial begin
    rst_n = 1'b0;
    i_Vbus_ref = 48*(2**20);
    i_Vbus = 45*(2**20);
    i_iL_GS = 1.5*(2**20);
    enable_GS = 1'b0;
    #50;
    rst_n = 1'b1;
    #500;
    rst_n = 1'b1;
    #2500000;
    i_Vbus = 50*(2**20);
    #2500000;
    rst_n = 1'b1;
    #2500000;
    rst_n = 1'b0;
    #5000000;

    // cambio de zona de trabajo
    i_Vbus = 45*(2**20);
    i_iL_GS = 12*(2**20);
    #50;
    rst_n = 1'b1;
    #500;
    rst_n = 1'b0;
    #2500000;
    i_Vbus = 50*(2**20);
    #2500000;
    rst_n = 1'b1;
    #2500000;
    rst_n = 1'b0;
    #5000000;
    $stop;
end

endmodule

