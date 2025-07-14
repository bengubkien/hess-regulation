`timescale 1ns/10ps

module tb_scalers ();

wire [31:0] data_o [4:0];  // sfix32_En20
reg [11:0] data_adc [4:0]; // ufix12

scaler_sc_current adap_I1( // relacionamos el conv 1 con los supercapaciores
			.i_sc_raw(data_adc[0]),
			.i_sc_scaled(data_o[0])
		);
	
scaler_load_voltage adap_V1(
        	.v_bus_raw(data_adc[1]),
        	.v_bus_scaled(data_o[1])
        );
			 
scaler_bat_current adap_I2(
			.i_bat_raw(data_adc[2]),
			.i_bat_scaled(data_o[2])
		);
	 
scaler_sc_voltage adap_V2(
        	.v_sc_raw(data_adc[3]),
        	.v_sc_scaled(data_o[3])
        );

scaler_bat_voltage adap_Vbat(
			.v_bat_raw(data_adc[4]),
			.v_bat_scaled(data_o[4])
		);

initial begin
    forever begin
    data_adc[0] <= 0;
    #50;
    data_adc[1] <= 0;
    #50;
    data_adc[2] <= 0;
    #50;
    data_adc[3] <= 0;
    #50;
    data_adc[4] <= 0;
    #50;
    
    data_adc[0] <= 2500;
    #50;
    data_adc[1] <= 2501;
    #50;
    data_adc[2] <= 2502;
    #50;
    data_adc[3] <= 2503;
    #50;
    data_adc[4] <= 2504;
    #50;

    data_adc[0] <= 4095;
    #50;
    data_adc[1] <= 4095;
    #50;
    data_adc[2] <= 4095;
    #50;
    data_adc[3] <= 4095;
    #50;
    data_adc[4] <= 4095;
    #50;
    $stop;
end
end

endmodule


