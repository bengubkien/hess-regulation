`timescale 1ns/1ns

module tb_rate_limiter ();

reg [31:0] Isc_ref_r;
reg [31:0] Ibat_ref_r;
reg [31:0] Vsc_ref_r;
reg [31:0] Vbus_ref_r;

reg [31:0] I_sc_ref;
reg [31:0] I_bat_ref;
reg [31:0] V_sc_ref;
reg [31:0] V_bus_ref;

reg SW;
reg reset_n;
reg sig_dly;
wire pe;
reg change_ref = 1'b0;
reg [7:0] count = 0;
reg [31:0] step = 0.001*(2**20);

reg MAX10_CLK1_50 = 1'b0;
parameter c_CLOCK_PERIOD_NS1 = 20;
always #(c_CLOCK_PERIOD_NS1/2)MAX10_CLK1_50 = ~MAX10_CLK1_50;

always @(posedge MAX10_CLK1_50) begin
	if(~reset_n)
		sig_dly <= 0;

	sig_dly <= SW;
end

assign pe = SW & ~sig_dly;

always @(posedge MAX10_CLK1_50) begin
	if (~reset_n) begin
		Isc_ref_r	<= 32'b0;
		Ibat_ref_r	<= 32'b0;
		Vsc_ref_r	<= 32'b0;
		Vbus_ref_r	<= 32'b0;
	end
	else if (pe) begin
		Isc_ref_r	<= I_sc_ref;
		Ibat_ref_r	<= I_bat_ref;
		Vsc_ref_r	<= V_sc_ref;
		change_ref	<= 1'b1;
	end
	if (change_ref) begin
		if (count == 8'hFA) begin
			count <= 8'b0;
            if ((Vbus_ref_r - V_bus_ref < step) || (V_bus_ref - Vbus_ref_r < step)) begin
				Vbus_ref_r <= V_bus_ref;
				change_ref <= 1'b0;
			end
			else if ((V_bus_ref - Vbus_ref_r > step) && (Vbus_ref_r < V_bus_ref)) begin
                Vbus_ref_r <= Vbus_ref_r + step;
            end
            else if ((Vbus_ref_r - V_bus_ref > step) && (Vbus_ref_r > V_bus_ref)) begin
                Vbus_ref_r <= Vbus_ref_r - step;
            end
			else begin
				Vbus_ref_r <= Vbus_ref_r;
			end
		end
        else begin
            count <= count + 8'b1;
        end
	end
end

initial begin
    forever begin
    reset_n <= 1'b1;
    SW <= 1'b0;
    #50;
    reset_n <= 1'b0;
    #50;
    reset_n <= 1'b1;
    #50;
    I_sc_ref    <= 0.5*(2**20);
    I_bat_ref   <= 2.5*(2**20);
    V_sc_ref    <= 30*(2**20);
    V_bus_ref   <= 48*(2**20);
    Vbus_ref_r  <= 0;
    #50;
    SW <= 1'b1;
	#50;
	SW <= 1'b0;
    #500000000;
	V_bus_ref   <= 45*(2**20);
	#500;
	SW <= 1'b1;
	#250000000;
	reset_n <= 1'b0;
	#250000000;
    $stop;
end
end

endmodule


