`timescale 1ns / 1ps

module KLV_package (
    input clk,
    input reset_n,
    input [7:0] i_command,
    input [7:0] i_ref_command,
    input i_make_klv,
    input [2*8-1:0] Isc,
    input [2*8-1:0] Vsc,
    input [2*8-1:0] Ibat,
    input [2*8-1:0] Vbus,
    input [4*8-1:0] Isc_ref,
    input [4*8-1:0] Vsc_ref,
    input [4*8-1:0] Ibat_ref,
    input [4*8-1:0] Vbus_ref,
    output [10*8-1:0] klv_data,
    output [7:0] klv_data_len,
    output reg init_klv_sending
);
  localparam IDLE = 8'b00000000;  //0
  localparam KLV_Isc = 8'b00000001;  //1
  localparam KLV_Ibat = 8'b00000010;  //2
  localparam KLV_Vsc = 8'b00000011;  //3
  localparam KLV_Vbus = 8'b00000100;  //4
  localparam KLV_Isc_Vsc = 8'b00000101;  //5
  localparam KLV_Ibat_Vbus = 8'b00000110;  //6
  localparam KLV_all = 8'b00000111;  //7
  localparam KLV_Isc_ref = 8'b00001100;  //12
  localparam KLV_Ibat_ref = 8'b00001101;  //13
  localparam KLV_Vsc_ref = 8'b00001110;  //14
  localparam KLV_Vbus_ref = 8'b00001111;  //15

  reg [7:0] i_command_case;
  // wire [7:0] i_command_case;
  // assign i_command_case = (i_ref_command != 0)? i_ref_command : i_command;

  wire [2*8-1:0] Isc_wr;
  wire [2*8-1:0] Vsc_wr;
  wire [2*8-1:0] Ibat_wr;
  wire [2*8-1:0] Vbus_wr;

  assign Isc_wr  = Isc;
  assign Vsc_wr  = Vsc;
  assign Ibat_wr = Ibat;
  assign Vbus_wr = Vbus;

  reg [7:0] klv_data_len_r;
  reg [10*8-1:0] klv_data_r;

  assign klv_data_len = klv_data_len_r;
  assign klv_data = klv_data_r;

  always @(posedge clk) begin
    if (!reset_n) begin
      i_command_case   <= IDLE;
      init_klv_sending <= 1'b0;
    end else begin
      init_klv_sending <= 1'b0;
      if (i_make_klv == 1) begin
        if (i_ref_command != 8'b0) begin
          i_command_case <= i_ref_command;
        end else begin
          i_command_case <= i_command;
        end
        case (i_command_case)
          IDLE: begin
            klv_data_len_r   <= 8'b0;
            init_klv_sending <= 1'b0;
          end
          KLV_Isc: begin
            klv_data_len_r <= 8'b00000100;
            klv_data_r <= {
              8'b1111_1111,
              8'b0001_0010,
              Isc_wr[2*8-1:0],
              8'b00000000,
              8'b00000000,
              8'b00000000,
              8'b00000000,
              8'b00000000,
              8'b00000000
            };
            init_klv_sending <= 1'b1;
          end
          KLV_Ibat: begin
            klv_data_len_r <= 8'b00000100;
            klv_data_r <= {
              8'b1111_1111,
              8'b0010_0010,
              Ibat_wr[2*8-1:0],
              8'b00000000,
              8'b00000000,
              8'b00000000,
              8'b00000000,
              8'b00000000,
              8'b00000000
            };
            init_klv_sending <= 1'b1;
          end
          KLV_Vsc: begin
            klv_data_len_r <= 8'b00000100;
            klv_data_r <= {
              8'b1111_1111,
              8'b0011_0010,
              Vsc_wr[2*8-1:0],
              8'b00000000,
              8'b00000000,
              8'b00000000,
              8'b00000000,
              8'b00000000,
              8'b00000000
            };
            init_klv_sending <= 1'b1;
          end
          KLV_Vbus: begin
            klv_data_len_r <= 8'b00000100;
            klv_data_r <= {
              8'b1111_1111,
              8'b0100_0010,
              Vbus_wr[2*8-1:0],
              8'b00000000,
              8'b00000000,
              8'b00000000,
              8'b00000000,
              8'b00000000,
              8'b00000000
            };
            init_klv_sending <= 1'b1;
          end
          KLV_Isc_Vsc: begin
            klv_data_len_r <= 8'b00000110;
            klv_data_r <= {
              8'b1111_1111,
              8'b0101_0100,
              Isc_wr[2*8-1:0],
              Vsc_wr[2*8-1:0],
              8'b00000000,
              8'b00000000,
              8'b00000000,
              8'b00000000
            };
            init_klv_sending <= 1'b1;
          end
          KLV_Ibat_Vbus: begin
            klv_data_len_r <= 8'b00000110;
            klv_data_r <= {
              8'b1111_1111,
              8'b0110_0100,
              Ibat_wr[2*8-1:0],
              Vbus_wr[2*8-1:0],
              8'b00000000,
              8'b00000000,
              8'b00000000,
              8'b00000000
            };
            init_klv_sending <= 1'b1;
          end
          KLV_all: begin
            klv_data_len_r <= 8'b0000_1010;
            klv_data_r <= {
              8'b1111_1111,
              8'b0111_1000,
              Isc_wr[2*8-1:0],
              Ibat_wr[2*8-1:0],
              Vsc_wr[2*8-1:0],
              Vbus_wr[2*8-1:0]
            };
            init_klv_sending <= 1'b1;
          end
          KLV_Isc_ref: begin
            klv_data_len_r <= 8'b00000110;
            klv_data_r <= {
              8'b1111_1111,
              8'b1100_0100,
              Isc_ref[4*8-1:0],
              8'b00000000,
              8'b00000000,
              8'b00000000,
              8'b00000000
            };
            init_klv_sending <= 1'b1;
          end
          KLV_Ibat_ref: begin
            klv_data_len_r <= 8'b00000110;
            klv_data_r <= {
              8'b1111_1111,
              8'b1101_0100,
              Ibat_ref[4*8-1:0],
              8'b00000000,
              8'b00000000,
              8'b00000000,
              8'b00000000
            };
            init_klv_sending <= 1'b1;
          end
          KLV_Vsc_ref: begin
            klv_data_len_r <= 8'b00000110;
            klv_data_r <= {
              8'b1111_1111,
              8'b1110_0100,
              Vsc_ref[4*8-1:0],
              8'b00000000,
              8'b00000000,
              8'b00000000,
              8'b00000000
            };
            init_klv_sending <= 1'b1;
          end
          KLV_Vbus_ref: begin
            klv_data_len_r <= 8'b00000110;
            klv_data_r <= {
              8'b1111_1111,
              8'b1111_0100,
              Vbus_ref[4*8-1:0],
              8'b00000000,
              8'b00000000,
              8'b00000000,
              8'b00000000
            };
            init_klv_sending <= 1'b1;
          end
          default: i_command_case <= IDLE;
        endcase
      end
    end
  end
endmodule
