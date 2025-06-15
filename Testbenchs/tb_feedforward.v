`timescale 1ns/10ps

`include "feedforward_Tension.v"

module tb_feedforward ();

wire [11:0] w_D_feedforward1;
wire [11:0] w_D_feedforward2;

reg enable1;
reg enable2;
reg [31:0] V_bus_ref;
reg [31:0] V_sc;
reg [31:0] V_bat;

feedforward_Tension ff1(
			.i_Vsc(V_sc),
			.i_Vbus_ref(V_bus_ref),
			.enable(enable1),
			.o_D_feedforward(w_D_feedforward1)
		);

feedforward_Tension ff2(
			.i_Vsc(V_bat),
			.i_Vbus_ref(V_bus_ref),
			.enable(enable2),
			.o_D_feedforward(w_D_feedforward2)
		  );

initial begin
    forever begin
        V_bus_ref <= 32'h0300_0000; //48V sfix32_En20
        V_sc <= 32'h0180_0000; //24V sfix32_En20
        V_bat <= 32'h01E0_0000; //30V sfix32_En20
        enable1 <= 1'b0;
		enable2 <= 1'b0;
		#50;
		enable1 <= 1'b1;
		enable2 <= 1'b1;
		#50
        $stop;
end
end

endmodule

