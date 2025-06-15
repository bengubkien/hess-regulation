`timescale 1ns/10ps

`include "../D_builder.v"

module tb_D_builder ();

reg [11:0] w_D_feedforward1; // ufix12_En12
reg [11:0] w_D_feedforward2; // ufix12_En12
reg [20:0] w_D_feedback1; // ufix12_En12
reg [20:0] w_D_feedback2; // ufix12_En12

wire [11:0] d1;				// ufix12
wire [11:0] d2;				// ufix12

D_builder D1(
		.i_D_feedforward(w_D_feedforward1),
		.i_D_feedback(w_D_feedback1),
		.o_D(d1)
		);

D_builder D2(
		.i_D_feedforward(w_D_feedforward2),
		.i_D_feedback(w_D_feedback2),
		.o_D(d2)
		);

initial begin
    forever begin
        w_D_feedforward1 <= 12'b1000_0000_0000; //0.5
        w_D_feedforward2 <= 12'b1000_0000_0000;
        w_D_feedback1    <= -0.4*(2**20); //0.25
        w_D_feedback2    <= -0.4*(2**20);
        #50;
        $stop;
end
end

endmodule