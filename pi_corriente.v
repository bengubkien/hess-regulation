`timescale 1 ns / 1 ns

module pi_corriente
          (input    clk,                                //! clock
           input    reset_n,                            //! reset
           input    enable_ki,                          //! enable_ki
           input    signed [31:0]    i_corrienteL_ref,  //! sfix32_En20
           input    signed [31:0]    i_corrienteL,      //! sfix32_En20
           output   signed [20:0]    o_D_feedback       //! sfix21_En20
          //  output signed [24:0] kp_i_r,
          //  output signed [24:0] ki_ts_r
           );

//    i_corrienteL_ref --->  -  ----------------kp------------->  + -----------> o_D_feedback
//                           ^         |                          ^
//                           |         |                          |
//    i_corrienteL     ------|         |                          |
//                                     |-ki * Ts-> + -------------|
//                                                 ^          |
//                                                 |          Z1
//                                                 |          |
//                                                 |----------|
    localparam NB_INPUT   = 32; //! NB of input
    localparam NBF_INPUT  = 20; //! NBF of input
    localparam NB_OUTPUT  = 21; //! NB of output
    localparam NBF_OUTPUT = 20; //! NBF of output

    localparam NB_ERROR   = NB_INPUT + 1; //! NB of error
    localparam NBF_ERROR  = NBF_INPUT; //! NBF of error

    localparam NB_K   = 25; //! NB of Constants
    localparam NBF_K  = 24; //! NBF of Constants

    localparam NB_MUL     = NB_ERROR  + NB_K;   //58
    localparam NBF_MUL    = NBF_ERROR + NBF_K;  //44
    localparam NBI_MUL    = NB_MUL - NBF_MUL;   //14

    localparam NB_ADD     = NB_MUL + 1;             //59
    localparam NBF_ADD    = NBF_MUL;                //44
    localparam NBI_ADD    = NB_ADD    - NBF_ADD;    //15

    localparam NB_SAT_INTEGRATOR = NBI_ADD - NBI_MUL; //1

    localparam NBI_OUTPUT = NB_OUTPUT - NBF_OUTPUT;
    localparam NB_SAT_OUTPUT     = (NBI_ADD) - (NBI_OUTPUT);

    wire signed [NB_ERROR - 1:0] error;                       //33,20
    wire signed [NB_K - 1:0] kp_i;                            //25,24
    wire signed [NB_K - 1:0] ki_ts;                           //25,24
    wire signed [NB_MUL - 1:0] kp_mul;                        //58,44
    wire signed [NB_MUL - 1:0] ki_ts_mul;                     //58,44
    wire signed [NB_ADD - 1:0] discrete_time_integrator;      //59,44
    wire signed [NB_MUL - 1:0] discrete_time_integrator_sat;  //58,44
    reg signed  [NB_MUL - 1:0] discrete_time_integrator_reg;  //58,44
    wire signed [NB_ADD - 1:0] D;                             //59,44

    // assign kp_i = 25'hA3D70;  //!kp_i = 0.02
    // assign ki_ts = (enable_ki)? 25'h7DD : 25'b0; //!ki_i * Ts = 12*0.000005

    assign kp_i = 25'hDD2F1;  //!kp_i = 0.027
    assign ki_ts = (enable_ki)? 25'h183F : 25'b0; //!ki_i * Ts = 37*0.000005

    assign kp_i_r  = kp_i;
    assign ki_ts_r = ki_ts;

    assign error = i_corrienteL_ref - i_corrienteL; //33,20
    assign kp_mul = error * kp_i; //33,20 * 25,24 = 58,44
    assign ki_ts_mul = error * ki_ts;//33,20 * 25,24 = 58,44
    assign discrete_time_integrator = discrete_time_integrator_reg + ki_ts_mul; //58,44 + 58,44 = 59,44
    
    assign discrete_time_integrator_sat = (~|discrete_time_integrator[NB_ADD-1 -:NB_SAT_OUTPUT]||&discrete_time_integrator[NB_ADD-1 -:NB_SAT_OUTPUT]) ? 
      discrete_time_integrator[(NBF_ADD-1) + NBI_MUL -:NB_MUL] : // saturacion y truncamiento
     (discrete_time_integrator[NB_ADD-1]) ? 58'b11_1111_1111_1110_0000_0000_0000_0000_0000_0000_0000_0000_0000_0000_0000 : 58'b00_0000_0000_0010_0000_0000_0000_0000_0000_0000_0000_0000_0000_0000_0000;
     
    assign D = kp_mul + discrete_time_integrator_sat;

    //assign DDD = discrete_time_integrator_sat;

    assign o_D_feedback = (~reset_n) ? {NB_OUTPUT{1'b0}} : (~|D[NB_ADD - 1 -: NB_SAT_OUTPUT]||&D[NB_ADD - 1-: NB_SAT_OUTPUT]) ? D[(NBF_ADD-1) + 2 -:NB_OUTPUT] :
    (D[NB_ADD-1]) ? {{1'b1},{NB_OUTPUT-1{1'b0}}} : {{1'b0},{NB_OUTPUT-1{1'b1}}};//! saturacion y truncamiento

    always @(posedge clk or negedge reset_n)
    begin : Discrete_Time_Integrator_reg_process
      if (~reset_n) begin
        discrete_time_integrator_reg <= {NB_MUL{1'b0}};
        end
      else begin
          discrete_time_integrator_reg <= discrete_time_integrator_sat;
        end
    end

endmodule