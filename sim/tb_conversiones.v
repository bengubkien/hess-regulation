`timescale 1ns/10ps

`include "../conversion_corriente_fp.v"
`include "../conversion_corriente_sc.v"
`include "../conversion_tension_bat.v"
`include "../conversion_tension_carga.v"
`include "../conversion_tension_sc.v"

module tb_conversiones ();

wire [31:0] data_o [4:0];  // sfix32_En20
reg [11:0] data_adc [4:0]; // ufix12

conversion_corriente_sc adap_I1( // relacionamos el conv 1 con los supercapaciores
			.i_conv_i(data_adc[0]),
			.o_conv_i(data_o[0])
		);
	
conversion_tension_carga adap_V1(
        	.i_conv_Vbus(data_adc[1]),
        	.o_conv_Vbus(data_o[1])
        );
			 
conversion_corriente_fp adap_I2(
			.i_conv_i(data_adc[2]),
			.o_conv_i(data_o[2])
		);
	 
conversion_tension_sc adap_V2(
        	.i_conv_Vsc(data_adc[3]),
        	.o_conv_Vsc(data_o[3])
        );

conversion_tension_bat adap_Vbat(
			.i_conv_bat(data_adc[4]),
			.o_conv_bat(data_o[4])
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


