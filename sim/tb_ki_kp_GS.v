`timescale 1ns/10ps

`include "../Ki.v"
`include "../Kp.v"

module tb_kpki ();

wire [31:0] kp, ki;// sfix32_En20
reg [31:0] iL;// sfix32_En20

Kp u_Kp (
    .i_iL_GS(iL),  // sfix32_En20
    .o_kp(kp)  // sfix32_En20
);

Ki u_Ki (
    .i_iL_GS(iL),  // sfix32_En20
    .o_ki(ki)  // sfix32_En20
);

initial begin
    forever begin
    iL <= 1.5*2**20;    //1.5A sfix32_En20
    #20;
    iL <= 4.5*2**20;    //4.5A sfix32_En20
    #20;
    iL <= 7.5*2**20;    //7.5A sfix32_En20
    #20;
    iL <= 10.5*2**20;   //10.5A sfix32_En20
    #20;
    iL <= 13.5*2**20;   //13.5A sfix32_En20
    #20;
    $stop;
end
end

endmodule

