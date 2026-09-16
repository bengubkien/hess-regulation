// Measures Kp and Ki of the supercapacitor voltage loop directly.
//
// This loop is deliberately slow: the thesis (section 5.4.1) specifies
// dynamics on the order of minutes so the lithium batteries are not stressed.
// That is why it is not checked closed loop: reaching steady state would mean
// simulating minutes, and a test of a few thousand cycles can only show that
// the output moves, not that the gains are right.
//
// So the controller characteristic is measured open loop, which can be checked
// exactly:
//
//   - proportional step:  output(t=0) = Kp * error
//   - integral ramp:      output grows at Ki * error
//
// Design values: Kp = 0.5, Ki = 0.05. Quantising ki_ts in Q24 with Ts = 4 us
// gives 0.0447, the nearest integer.

`timescale 1 ns / 1 ns

module tb_pi_voltage ();

  //--------------------------------------------------------------------
  // Parametros
  //--------------------------------------------------------------------
  parameter CLK_PERIOD = 4000;              // 4 us -> 250 kHz
  parameter Q20        = 1 << 20;
  parameter real TS    = 4.0e-6;

  // Diseno esperado
  parameter real KP_DIS = 0.5;
  parameter real KI_DIS = 3.0 / 16777216.0 / TS;   // ki_ts / 2^24 / Ts = 0.0447

  //--------------------------------------------------------------------
  // DUT signals
  //--------------------------------------------------------------------
  reg                clk = 1'b0;
  reg                reset_n;
  reg  signed [31:0] v_sc_ref;
  reg  signed [31:0] v_sc;
  wire signed [31:0] control_action;

  integer pass_count  = 0;
  integer fail_count  = 0;
  integer total_tests = 0;

  integer n;
  integer salida_ini, salida_fin;
  real    kp_medido, ki_medido;

  //--------------------------------------------------------------------
  // Infraestructura
  //--------------------------------------------------------------------
  task check;
    input [511:0] name;
    input         condition;
    begin
      total_tests = total_tests + 1;
      if (condition) begin
        pass_count = pass_count + 1;
        $display("[PASS] %0s", name);
      end else begin
        fail_count = fail_count + 1;
        $display("[FAIL] %0s", name);
      end
    end
  endtask

  // Leave the integrator at zero and apply a constant error
  task aplicar_error;
    input signed [31:0] err_q20;
    begin
      reset_n  = 1'b0;
      v_sc_ref = 32'sd0;
      v_sc     = 32'sd0;
      repeat (4) @(posedge clk);
      v_sc_ref = err_q20;
      reset_n  = 1'b1;
      @(posedge clk);
    end
  endtask

  //--------------------------------------------------------------------
  // DUT
  //--------------------------------------------------------------------
  pi_voltage DUT (
    .clk           (clk),
    .reset_n       (reset_n),
    .v_sc_ref      (v_sc_ref),
    .v_sc          (v_sc),
    .control_action(control_action)
  );

  always #(CLK_PERIOD / 2) clk = ~clk;

  //--------------------------------------------------------------------
  // Test sequence
  //--------------------------------------------------------------------
  initial begin
    $display("========================================");
    $display(" Phase 2.2: Supercapacitor voltage PI");
    $display("========================================");

    //------------------------------------------------------------------
    // Prueba 1: reset
    //------------------------------------------------------------------
    reset_n  = 1'b0;
    v_sc_ref = 32'sd10 * Q20;
    v_sc     = 32'sd0;
    repeat (4) @(posedge clk);
    check("Reset: control_action = 0", control_action == 32'sd0);

    //------------------------------------------------------------------
    // Test 2: proportional gain
    //------------------------------------------------------------------
    // With the integrator at zero, the immediate output is Kp * error.
    aplicar_error(32'sd1 * Q20);              // error = 1.0 V
    salida_ini = control_action;
    kp_medido  = salida_ini / 1048576.0;      // the error is 1.0 V
    $display("  Kp measured = %f  (design %f)", kp_medido, KP_DIS);
    check("Proportional gain = 0.5",
          kp_medido > 0.49 && kp_medido < 0.51);

    //------------------------------------------------------------------
    // Test 3: integral gain
    //------------------------------------------------------------------
    // Holding the error, the output grows at Ki * error.
    n = 100000;                               // 100000 * 4 us = 0.4 s
    repeat (n) @(posedge clk);
    salida_fin = control_action;
    ki_medido  = ((salida_fin - salida_ini) / 1048576.0) / (n * TS);
    $display("  Ki measured = %f  (design %f)", ki_medido, KI_DIS);
    check("Integral gain ~ 0.045",
          ki_medido > KI_DIS * 0.98 && ki_medido < KI_DIS * 1.02);

    //------------------------------------------------------------------
    // Test 4: the dynamics are on the order of minutes
    //------------------------------------------------------------------
    // With 1 V of error the current reference must take more than a minute to
    // travel 10 A. If the wrong output scaling (x1024) is reintroduced, this
    // check catches it immediately.
    $display("  Time to 10 A with 1 V of error: %f s", 10.0 / ki_medido);
    check("Slow dynamics: more than 60 s to reach 10 A", (10.0 / ki_medido) > 60.0);

    //------------------------------------------------------------------
    // Prueba 5: signo
    //------------------------------------------------------------------
    aplicar_error(-32'sd1 * Q20);             // error = -1.0 V
    check("A negative error gives a negative action", control_action < 0);

    //------------------------------------------------------------------
    // Test 6: reset mid-operation
    //------------------------------------------------------------------
    reset_n = 1'b0;
    repeat (2) @(posedge clk);
    check("Reset during operation: control_action = 0",
          control_action == 32'sd0);

    //------------------------------------------------------------------
    // Resumen
    //------------------------------------------------------------------
    $display("========================================");
    $display(" Voltage PI: %0d/%0d PASSED", pass_count, total_tests);
    if (fail_count > 0)
      $display(" *** %0d FAILED ***", fail_count);
    else
      $display(" ALL TESTS PASSED");
    $display("========================================");
    $stop;
  end

endmodule
