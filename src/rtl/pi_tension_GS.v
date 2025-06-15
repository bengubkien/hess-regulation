`timescale 1 ns / 1 ns

module pi_tension_GS
          (input   clk,
           input   reset_n,
           input   enable_GS,                        // enable_GS (1: GS, 0: zona 1)
           input   signed [31:0]  i_Vbus_ref,        // sfix32_En20
           input   signed [31:0]  i_Vbus,            // sfix32_En20
           input   signed [31:0]  i_iL_GS,           // sfix32_En20
           output  signed [31:0]  o_pi
          //  output signed [31:0] kp_r,
          //  output signed [31:0] ki_r,
          //  output signed [24:0] Ts_r
           );             // sfix32_En20

//    i_iL_GS --------> [Kp]
//               |----> [Ki]
//                          
//    i_Vbus_ref --->  -  ----------------kp------------->  + -----------> o_pi
//                     ^         |                          ^
//                     |         |                          |
//    i_Vbus     ------|         |                          |
//                               |-ki * Ts-> + -------------|
//                                           ^          |
//                                           |          Z1
//                                           |          |
//                                           |----------|
    localparam NB_INPUT   = 32; //! NB of input
    localparam NBF_INPUT  = 20; //! NBF of input
    localparam NB_OUTPUT  = 32; //! NB of output
    localparam NBF_OUTPUT = 20; //! NBF of output

    localparam NB_ERROR   = NB_INPUT + 1; //! NB of error
    localparam NBF_ERROR  = NBF_INPUT; //! NBF of error

    localparam NB_TS   = 25; //! NB of Constants
    localparam NBF_TS  = 24; //! NBF of Constants

    localparam NB_MUL     = NB_ERROR  + NB_TS;   //58
    localparam NBF_MUL    = NBF_ERROR + NBF_TS;  //44
    localparam NBI_MUL    = NB_MUL - NBF_MUL;   //14

    localparam NB_ADD     = NB_MUL + 1;             //59
    localparam NBF_ADD    = NBF_MUL;                //44
    localparam NBI_ADD    = NB_ADD    - NBF_ADD;    //15

    localparam NB_SAT_INTEGRATOR = NBI_ADD - NBI_MUL; //1

    localparam NBI_OUTPUT = NB_OUTPUT - NBF_OUTPUT;
    localparam NB_SAT_OUTPUT     = (NBI_ADD) - (NBI_OUTPUT);

    wire signed [NB_ERROR - 1:0] error;                       //33,20
    wire signed [31:0] Kp_out;
    wire signed [31:0] Ki_out;
    wire signed [31:0] Kp_fixed;
    wire signed [31:0] Ki_fixed;
    wire signed [24:0] Ts;                                    //25,24
    wire signed [65 - 1:0] kp_mul;                            //65,40
    wire signed [58 - 1:0] kp_mul_sat;                        //58,44
    wire signed [65 - 1:0] ki_mul;                            //65,40
    wire signed [90 - 1:0] ki_ts_mul;                         //90,64
    wire signed [NB_MUL - 1:0] ki_ts_mul_sat;                 //58,44
    wire signed [NB_ADD - 1:0] discrete_time_integrator;      //59,44
    wire signed [NB_MUL - 1:0] discrete_time_integrator_sat;  //58,44
    reg signed  [NB_MUL - 1:0] discrete_time_integrator_reg;  //58,44
    wire signed [NB_ADD - 1:0] pi;                            //59,44

    Kp u_Kp (.i_iL_GS(i_iL_GS),   // sfix32_En20
    .o_kp(Kp_out)                 // sfix32_En20
    );

    Ki u_Ki (.i_iL_GS(i_iL_GS),   // sfix32_En20
    .o_ki(Ki_out)                 // sfix32_En20
    );

    assign Kp_fixed = 32'h175C29; //lento Kp = 1.46  Ki = 99
    assign Ki_fixed = 32'h6300000; //lento

    // assign Kp_fixed = 32'h28F5C2;  //zona 1 Kp = 2.56   Ki = 187
    // assign Ki_fixed = 32'hBB00000; //zona 1
    assign Ts = 25'h000054; // 54h÷2^24 = 5e-6

    // assign kp_r = Kp_out;
    // assign ki_r = Ki_out;
    // assign Ts_r = Ts;
   
    assign error = i_Vbus_ref - i_Vbus; //33,20
    assign kp_mul = (enable_GS)? error * Kp_out : error * Kp_fixed;                 //33,20 * 32,20 = 65,40
    assign kp_mul_sat = (~|kp_mul[65 - 1 -: 1]||&kp_mul[65 - 1 -: 1]) ? {kp_mul[(40-1) + 14 -:54],{4{1'b0}}} :
    (kp_mul[65-1]) ? {{1'b1},{58-1{1'b0}}} : {{1'b0},{58-1{1'b1}}};//! saturacion y truncamiento;

    assign ki_mul = (enable_GS)? error * Ki_out : error * Ki_fixed;                 //33,20 * 32,20 = 65,40
    assign ki_ts_mul = Ts * ki_mul;                 //65,40 * 25,24 = 90,64

    assign ki_ts_mul_sat = (~|ki_ts_mul[90 - 1 -: 12]||&ki_ts_mul[90 - 1 -: 12]) ? {ki_ts_mul[(64-1) + 14 -:58]} :
    (ki_ts_mul[90-1]) ? {{1'b1},{58-1{1'b0}}} : {{1'b0},{58-1{1'b1}}};//! saturacion y truncamiento;

    assign discrete_time_integrator = discrete_time_integrator_reg + ki_ts_mul_sat; //58,44 + 58,44 = 59,44
   
    assign discrete_time_integrator_sat = ( discrete_time_integrator <= {{9{1'b0}},{1'b1},{5{1'b0}},{44{1'b0}}} || discrete_time_integrator >= {{9{1'b1}},{1'b1},{5{1'b0}},{44{1'b0}}} ) ? 
      discrete_time_integrator[(NBF_ADD-1) + NBI_MUL -:NB_MUL] : // saturacion y truncamiento
      (discrete_time_integrator[NB_ADD-1]) ? {{8{1'b1}},{1'b1},{5{1'b0}},{44{1'b0}}} : {{8{1'b0}},{1'b1},{5{1'b0}},{44{1'b0}}};

    assign pi = kp_mul_sat + discrete_time_integrator_sat;

    assign o_pi = (reset_n == 1'b0) ? {{NB_OUTPUT{1'b0}}} : ( pi <= {{10{1'b0}},{1'b1},{5{1'b0}},{43{1'b0}}} || pi >= {{10{1'b1}},{1'b1},{5{1'b0}},{43{1'b0}}} ) ? pi[(NBF_ADD-1) +  NBI_OUTPUT -:NB_OUTPUT] :
    (pi[59 - 1]) ? {{8{1'b1}},{{5{1'b0}}},{19{1'b0}}} : {{7{1'b0}},{1'b1},{5{1'b0}},{19{1'b0}}};//! saturacion y truncamiento

    always @(posedge clk or negedge reset_n)
    begin : Discrete_Time_Integrator_reg_process
      if (reset_n == 1'b0) begin
        discrete_time_integrator_reg <= {NB_MUL{1'b0}};
        end
      else begin
          discrete_time_integrator_reg <= discrete_time_integrator_sat;
        end
    end

endmodule  // pi_tension_GS

