`timescale 1ns / 1ps

module Rx_decoder (
    input wire clk,
    input wire clk_50,
    input wire reset_n,
    input wire ref_load,
    input wire dvrx,
    input wire [7:0] Rx_data,
    input wire ref_sent,
    output reg [7:0] rx_command,
    output reg [7:0] tx_ref,
    output reg [31:0] Isc_ref = 32'b0,
    output reg [31:0] Ibat_ref = 32'b0,
    output reg [31:0] Vsc_ref = 32'b0,
    output reg [31:0] Vbus_ref = 32'b0
);
  localparam REF = 8'b1000_1111;
  localparam IDLE = 8'b1000_0000;
  localparam WAIT_NEW_DATA = 8'b1000_0001;
  localparam READ_REF0 = 8'b1000_0010;
  localparam READ_REF1 = 8'b1000_0011;
  localparam ASSIGN_REF0 = 8'b1000_0100;
  localparam ASSIGN_REF1 = 8'b1000_0101;
  localparam Isc_ref_case = 8'b0000_1000;  //8   comandos para redefinir referencias
  localparam Ibat_ref_case = 8'b0000_1001;  //9
  localparam Vsc_ref_case = 8'b0000_1010;  //10
  localparam Vbus_ref_case = 8'b0000_1011;  //11

  reg [7:0] case_command_aux;
  reg [7:0] case_command = IDLE;
  reg [1:0] data_counter;
  reg [23:0] data_temp;
  reg sent;

  reg [31:0] I_sc_ref = 32'b0;
  reg [31:0] I_bat_ref = 32'b0;
  reg [31:0] V_sc_ref = 32'b0;
  reg [31:0] V_bus_ref = 32'b0;

  reg sig_dly;
  wire pe;
  reg change_ref = 1'b0;

  reg [7:0] count = 0;
  reg [31:0] step = 0.001 * (2 ** 20);  // 200*0.000005

  always @(posedge clk_50) begin
    case (case_command)
      IDLE: begin
        if (dvrx == 1) begin
          case_command <= WAIT_NEW_DATA;
        end else if (dvrx == 0 && ref_sent == 1) case_command <= IDLE;
      end

      WAIT_NEW_DATA: begin
        if (dvrx == 0) begin
          if (Rx_data <= 8'b0000_0111) begin
            rx_command <= Rx_data;
            tx_ref <= 8'b0000_0000;
            case_command <= IDLE;
          end else if (Rx_data <= 8'b0000_1011) begin
            tx_ref <= 8'b0000_0000;
            case_command_aux <= Rx_data;
            case_command <= READ_REF0;
            data_counter <= 2'b00;
            data_temp <= 24'b0000_0000_0000_0000_0000_0000;
          end else begin
            tx_ref <= Rx_data;
            sent <= 1'b0;
            case_command <= REF;
          end
        end else case_command <= WAIT_NEW_DATA;
      end

      REF: begin
        if (ref_sent == 1) begin
          sent <= 1'b1;
        end else if (sent == 1'b1 && ref_sent == 0) begin
          tx_ref <= 8'b0000_0000;
          case_command <= IDLE;
        end else if (ref_sent == 0) begin
          case_command <= REF;
        end
      end

      READ_REF0: begin
        if (dvrx == 1) case_command <= READ_REF1;
        else case_command <= READ_REF0;
      end

      READ_REF1: begin
        if (dvrx == 0) begin
          data_temp[23-8*data_counter-:8] <= Rx_data;
          data_counter <= data_counter + 2'b01;
          if (data_counter == 2'b10) case_command <= ASSIGN_REF0;
          else case_command <= READ_REF0;
        end else case_command <= READ_REF1;
      end


      ASSIGN_REF0: begin
        if (dvrx == 1) case_command <= ASSIGN_REF1;
        else case_command <= ASSIGN_REF0;
      end


      ASSIGN_REF1: begin
        if (dvrx == 0) begin
          case (case_command_aux)
            Isc_ref_case:  I_sc_ref <= {data_temp, Rx_data};
            Ibat_ref_case: I_bat_ref <= {data_temp, Rx_data};
            Vsc_ref_case:  V_sc_ref <= {data_temp, Rx_data};
            Vbus_ref_case: V_bus_ref <= {data_temp, Rx_data};
          endcase
          case_command <= IDLE;
        end else case_command <= ASSIGN_REF1;
      end

      default: case_command <= IDLE;
    endcase
  end

  always @(posedge clk) begin
    if (~reset_n) sig_dly <= 0;

    sig_dly <= ref_load;
  end

  assign pe = ref_load & ~sig_dly;

  always @(posedge clk) begin
    if (~reset_n) begin
      Isc_ref  <= 32'b0;
      Ibat_ref <= 32'b0;
      Vsc_ref  <= 32'b0;
      Vbus_ref <= 32'b0;
    end else if (pe) begin
      Isc_ref <= I_sc_ref;
      Ibat_ref <= I_bat_ref;
      Vsc_ref <= V_sc_ref;
      change_ref <= 1'b1;
      count <= 8'b0;
    end else if (change_ref) begin
      if (Vbus_ref - V_bus_ref < step || V_bus_ref - Vbus_ref < step) begin
        Vbus_ref   <= V_bus_ref;
        change_ref <= 1'b0;
      end else if ((V_bus_ref - Vbus_ref > step) && (Vbus_ref < V_bus_ref)) begin
        Vbus_ref <= Vbus_ref + step;
        count <= count + 8'b1;
      end else if ((Vbus_ref - V_bus_ref > step) && (Vbus_ref > V_bus_ref)) begin
        Vbus_ref <= Vbus_ref - step;
        count <= count + 8'b1;
      end else begin
        change_ref <= 1'b0;
      end
    end
  end
endmodule
