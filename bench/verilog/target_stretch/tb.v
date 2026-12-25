// Standalone reproducer: the core as a target (address 0x48) answers a 1-byte read with 0x10.
// It holds SCL low until its CPU has written TXR, 300 clocks late. When it lets SCL go, the
// first data bit must already be on SDA: SDA may change only while SCL is low. A plain
// controller in this file drives SCL at 400 kHz and samples SDA once SCL reads high.
// +rise=<n>: clocks a released SCL takes to read high (0: an ideal fast edge).
// Prints the byte read and how many clocks the core set SDA before it let SCL go.
`timescale 1ns/1ps

module tb;
  reg clk = 0, rst = 1;
  always #8 clk = ~clk;                                    // 62.5 MHz

  reg [2:0] adr = 0; reg [7:0] dat = 0; reg cyc = 0, we = 0;
  wire [7:0] q; wire ack, scl_o, scl_oen, sda_o, sda_oen;
  reg m_scl = 1, m_sda = 1;                                // the controller, open drain
  integer rise, up = 0;
  wire scl_rel = m_scl & (scl_oen | scl_o);
  always @(posedge clk) up <= scl_rel === 1'b1 ? up + 1 : 0;
  wire scl = scl_rel & (up >= rise);
  wire sda = m_sda & (sda_oen | sda_o);

  i2c_master_top #(.ARST_LVL(1'b0)) dut(.wb_clk_i(clk), .wb_rst_i(rst), .arst_i(1'b1),
    .wb_adr_i(adr), .wb_dat_i(dat), .wb_dat_o(q), .wb_we_i(we), .wb_stb_i(cyc), .wb_cyc_i(cyc),
    .wb_ack_o(ack), .wb_inta_o(), .scl_pad_i(scl), .scl_pad_o(scl_o), .scl_padoen_o(scl_oen),
    .sda_pad_i(sda), .sda_pad_o(sda_o), .sda_padoen_o(sda_oen));

  task wbw(input [2:0] a, input [7:0] d);
    begin
      @(posedge clk); adr <= a; dat <= d; we <= 1; cyc <= 1;
      @(posedge clk); while (!ack) @(posedge clk);
      cyc <= 0; we <= 0;
    end
  endtask
  task wbr(input [2:0] a, output [7:0] d);
    begin
      @(posedge clk); adr <= a; we <= 0; cyc <= 1;
      @(posedge clk); while (!ack) @(posedge clk);
      d = q; cyc <= 0;
    end
  endtask

  // the target's CPU: answer a data request with 0x10, 300 clocks late
  reg [7:0] sr;
  initial begin
    if (!$value$plusargs("rise=%d", rise)) rise = 0;
    repeat (4) @(posedge clk); rst <= 0;
    wbw(0, 29); wbw(1, 0);                                 // prescale
    wbw(7, 8'h48); wbw(2, 8'hA0);                          // slave address 0x48; EN, slave EN
    forever begin
      wbr(4, sr);
      if (sr[2]) begin wbw(3, 8'h10); repeat (300) @(posedge clk); wbw(4, 8'h03); end
    end
  end

  // the first time the core holds SCL, the first SDA drive after that, and the release
  integer cyc_n = 0, held = -1, sda_set = -1, let_go = -1;
  always @(posedge clk) begin
    cyc_n = cyc_n + 1;
    if (held < 0 && !scl_oen) held = cyc_n;
    if (held >= 0 && sda_set < 0 && !sda_oen) sda_set = cyc_n;
    if (held >= 0 && let_go < 0 && scl_oen) let_go = cyc_n;
  end

  // the controller: 156 clocks a bit, SDA set mid-low, sampled once SCL reads high
  task bitc(input b, output r);
    begin
      m_scl = 0; repeat (39) @(posedge clk); m_sda = b; repeat (39) @(posedge clk);
      m_scl = 1; @(posedge clk); while (!scl) @(posedge clk);
      r = sda; repeat (78) @(posedge clk);
    end
  endtask

  integer i; reg r; reg [7:0] got;
  initial begin
    repeat (400) @(posedge clk);
    m_sda = 0; repeat (78) @(posedge clk);                 // START
    for (i = 7; i >= 0; i = i - 1) bitc(8'h91 >> i, r);    // address 0x48, read
    bitc(1, r);                                            // the target's ACK
    for (i = 7; i >= 0; i = i - 1) begin bitc(1, r); got[i] = r; end
    bitc(1, r);                                            // NACK
    m_scl = 0; repeat (39) @(posedge clk); m_sda = 0; repeat (39) @(posedge clk);
    m_scl = 1; repeat (78) @(posedge clk); m_sda = 1;      // STOP
    $display("rise %0d: read %h (sent 10), SDA set %0d clocks %0s SCL let go%0s", rise, got,
             let_go > sda_set ? let_go - sda_set : sda_set - let_go,
             let_go > sda_set ? "before" : "after", got != 8'h10 ? "  WRONG" : "");
    $finish;
  end
endmodule
