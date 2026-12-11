// Register and table store of the DLL. Holds every register and table the blocks read
// (node ID, config, Mapper, addressing, demux tables, packet counters, error counters)
// and implements the register bus used by the OAM CAD engine.
// Register addresses are placeholders (see dll_pkg).
module dll_regs
  import dll_pkg::*;
#(
  parameter logic [15:0] CFG1_RESET   = 16'h0000,  // bit0 root, bit1 security, bit2 downstream
  parameter logic [15:0] CFG2_RESET   = 16'h0000,
  parameter logic [15:0] VENDOR_RESET = 16'h0000,
  parameter logic [15:0] DEVICE_RESET = 16'h0000
) (
  input  logic              clk,
  input  logic              rst_n,
  // ---- register bus (single outstanding access, ack one cycle after the request) ----
  input  logic              reg_rd,
  input  logic              reg_wr,
  input  logic [2:0]        reg_domain,
  input  logic [5:0]        reg_dlp,
  input  logic [14:0]       reg_addr,
  input  logic [15:0]       reg_wdata,
  output logic              reg_ack,
  output logic [15:0]       reg_rdata,
  output logic [1:0]        reg_status,
  // ---- direct writes from other blocks ----
  input  logic              nid_wr,          // StartEnum: set own nodeID
  input  logic [4:0]        nid_val,
  input  logic              ctl_line_wr,     // StartTDD: load DLLlinemin / DLLlinemax
  input  logic [15:0]       ctl_line_min,
  input  logic [15:0]       ctl_line_max,
  // ---- configuration outputs ----
  output logic [4:0]        node_id,
  output logic              is_root,
  output logic              sec_enabled,
  output logic              downstream,
  output logic [15:0]       dllcfg1,
  output logic [15:0]       dllcfg2,
  output logic [15:0]       vendor_id,
  output logic [15:0]       device_id,
  output logic [4:0]        oam_def_target,
  // ---- Mapper ----
  input  logic [CNT_W-1:0]  map_counter,
  output logic [CNT_W-1:0]  cnt_min,
  output logic [CNT_W-1:0]  cnt_max,
  output logic [15:0]       line_min,
  output logic [15:0]       line_max,
  output logic [CNT_W-1:0]  map_mask [N_LINES],
  output logic [CNT_W-1:0]  map_cmp  [N_LINES],
  output logic [5:0]        map_id   [N_LINES],
  // ---- addressing and stream types ----
  output logic [4:0]        tx_tgt   [N_DLP][4],
  output logic [N_DLP-1:0]  tx_is_mc,
  output logic [1:0]        tx_stype [N_DLP],
  output logic [1:0]        rx_stype [N_DLP],
  // ---- demux tables ----
  output logic [10:0]       dmx1_key [N_DLP],     // {nodeID, streamID}
  output logic [N_DLP-1:0]  dmx1_valid,
  output logic [5:0]        dmx2_id  [32],
  output logic [31:0]       dmx2_valid,
  // ---- packet ID counters (3.5.1.1) ----
  input  logic [5:0]        tx_pid_rd_id,
  output logic [7:0]        tx_pid_rd_val,
  input  logic              tx_pid_inc,
  input  logic [5:0]        tx_pid_inc_id,
  input  logic [5:0]        rx_pid_rd_id,
  output logic [7:0]        rx_pid_rd_val,
  input  logic              rx_pid_wr,
  input  logic [5:0]        rx_pid_wr_id,
  input  logic [7:0]        rx_pid_wr_val,
  // ---- error events (one-cycle pulses) ----
  input  logic              ev_undec,
  input  logic              ev_dup,
  input  logic              ev_miss,
  input  logic              ev_d1miss,
  input  logic              ev_d2miss,
  input  logic [3:0]        ev_oam           // {payload dec, miss id, dup id, header dec}
);
  logic [4:0]  r_node;
  logic [15:0] r_cfg1, r_cfg2, r_vendor, r_device;
  logic [4:0]  r_deftgt;
  logic [CNT_W-1:0] r_cmin, r_cmax;
  logic [15:0] r_lmin, r_lmax;
  logic [CNT_W-1:0] r_mask [N_LINES];
  logic [CNT_W-1:0] r_cmp  [N_LINES];
  logic [5:0]       r_mid  [N_LINES];
  logic [4:0]  r_tgt [N_DLP][4];
  logic [1:0]  r_txst [N_DLP];
  logic [1:0]  r_rxst [N_DLP];
  logic [7:0]  r_txpid [N_DLP];
  logic [7:0]  r_rxpid [N_DLP];
  logic [10:0] r_d1k [N_DLP];
  logic [N_DLP-1:0] r_d1v;
  logic [5:0]  r_d2i [32];
  logic [31:0] r_d2v;
  logic [7:0]  c_undec, c_dup, c_miss, c_d1, c_d2;
  logic [3:0]  r_oamerr;

  // ---------------- outputs ----------------
  assign node_id        = r_node;
  assign dllcfg1        = r_cfg1;
  assign dllcfg2        = r_cfg2;
  assign vendor_id      = r_vendor;
  assign device_id      = r_device;
  assign is_root        = r_cfg1[CFG1_ROOT];
  assign sec_enabled    = r_cfg1[CFG1_SEC];
  assign downstream     = r_cfg1[CFG1_DOWN];
  assign oam_def_target = r_deftgt;
  assign cnt_min        = r_cmin;
  assign cnt_max        = r_cmax;
  assign line_min       = r_lmin;
  assign line_max       = r_lmax;
  assign dmx1_valid     = r_d1v;
  assign dmx2_valid     = r_d2v;
  assign tx_pid_rd_val  = r_txpid[tx_pid_rd_id];
  assign rx_pid_rd_val  = r_rxpid[rx_pid_rd_id];
  always_comb begin
    for (int i = 0; i < N_LINES; i++) begin
      map_mask[i] = r_mask[i]; map_cmp[i] = r_cmp[i]; map_id[i] = r_mid[i];
    end
    for (int i = 0; i < N_DLP; i++) begin
      for (int k = 0; k < 4; k++) tx_tgt[i][k] = r_tgt[i][k];
      tx_is_mc[i] = (r_tgt[i][1] != 5'd0) || (r_tgt[i][2] != 5'd0) || (r_tgt[i][3] != 5'd0);
      tx_stype[i] = r_txst[i];
      rx_stype[i] = r_rxst[i];
      dmx1_key[i] = r_d1k[i];
    end
    for (int i = 0; i < 32; i++) dmx2_id[i] = r_d2i[i];
  end

  // ---------------- register bus decode ----------------
  logic [6:0] win;
  logic [5:0] idx6;
  logic [1:0] word;
  assign win  = reg_addr[14:8];
  assign idx6 = reg_addr[7:2];
  assign word = reg_addr[1:0];

  logic [15:0] rd_val;
  logic [1:0]  rd_stat;   // status a read would return
  logic [1:0]  wr_stat;   // status a write would return
  always_comb begin
    rd_val = 16'd0; rd_stat = RS_NOADDR; wr_stat = RS_NOADDR;
    case (reg_domain)
      DOM_DLL: begin
        if (win == 7'd0) begin
          rd_stat = RS_OK; wr_stat = RS_OK;
          case (reg_addr)
            A_NODE_ID:    rd_val = {11'd0, r_node};
            A_DLLCFG1:    rd_val = r_cfg1;
            A_DLLCFG2:    rd_val = r_cfg2;
            A_VENDOR:     begin rd_val = r_vendor; wr_stat = RS_DENIED; end
            A_DEVICE:     begin rd_val = r_device; wr_stat = RS_DENIED; end
            A_CNT:        begin rd_val = 16'(map_counter); wr_stat = RS_DENIED; end
            A_CNT_MIN:    rd_val = 16'(r_cmin);
            A_CNT_MAX:    rd_val = 16'(r_cmax);
            A_LINE_MIN:   rd_val = r_lmin;
            A_LINE_MAX:   rd_val = r_lmax;
            A_CNT_2210:   begin rd_val = {c_undec, c_dup}; wr_stat = RS_DENIED; end
            A_CNT_2211:   begin rd_val = {c_miss, 8'd0};   wr_stat = RS_DENIED; end
            A_CNT_2147:   begin rd_val = {c_d1, c_d2};     wr_stat = RS_DENIED; end
            A_OAMERR:     rd_val = {12'd0, r_oamerr};
            A_OAM_DEFTGT: rd_val = {11'd0, r_deftgt};
            default:      begin rd_stat = RS_NOADDR; wr_stat = RS_NOADDR; end
          endcase
        end else if (win == W_MAP) begin
          if (idx6 < 6'(N_LINES) && word != 2'd3) begin
            rd_stat = RS_OK; wr_stat = RS_OK;
            case (word)
              2'd0: rd_val = 16'(r_mask[idx6[3:0]]);
              2'd1: rd_val = 16'(r_cmp[idx6[3:0]]);
              default: rd_val = {10'd0, r_mid[idx6[3:0]]};
            endcase
          end
        end else if (win == W_DMX1) begin
          if (reg_addr[7:6] == 2'd0) begin
            rd_stat = RS_OK; wr_stat = RS_OK;
            rd_val = {4'd0, r_d1v[reg_addr[5:0]], r_d1k[reg_addr[5:0]]};
          end
        end else if (win == W_DMX2) begin
          if (reg_addr[7:5] == 3'd0) begin
            rd_stat = RS_OK; wr_stat = RS_OK;
            rd_val = {9'd0, r_d2v[reg_addr[4:0]], r_d2i[reg_addr[4:0]]};
          end
        end
      end
      DOM_TXP: begin
        rd_stat = RS_OK; wr_stat = RS_OK;
        case (reg_addr)
          P_TGT0: rd_val = {11'd0, r_tgt[reg_dlp][0]};
          P_TGT1: rd_val = {11'd0, r_tgt[reg_dlp][1]};
          P_TGT2: rd_val = {11'd0, r_tgt[reg_dlp][2]};
          P_TGT3: rd_val = {11'd0, r_tgt[reg_dlp][3]};
          P_STYPE: rd_val = {14'd0, r_txst[reg_dlp]};
          P_PID:   rd_val = {8'd0, r_txpid[reg_dlp]};
          default: begin rd_stat = RS_NOADDR; wr_stat = RS_NOADDR; end
        endcase
      end
      DOM_RXP: begin
        rd_stat = RS_OK; wr_stat = RS_OK;
        case (reg_addr)
          P_STYPE: rd_val = {14'd0, r_rxst[reg_dlp]};
          P_PID:   rd_val = {8'd0, r_rxpid[reg_dlp]};
          default: begin rd_stat = RS_NOADDR; wr_stat = RS_NOADDR; end
        endcase
      end
      default: begin end
    endcase
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      reg_ack <= 1'b0; reg_rdata <= '0; reg_status <= RS_OK;
      r_node <= CFG1_RESET[CFG1_ROOT] ? ROOT_NODE_ID : 5'd0; r_cfg1 <= CFG1_RESET; r_cfg2 <= CFG2_RESET;
      r_vendor <= VENDOR_RESET; r_device <= DEVICE_RESET; r_deftgt <= ROOT_NODE_ID;
      r_cmin <= '0; r_cmax <= '0; r_lmin <= '0; r_lmax <= 16'(N_LINES - 1);
      r_d1v <= '0; r_d2v <= '0;
      for (int i = 0; i < N_LINES; i++) begin r_mask[i] <= '0; r_cmp[i] <= '0; r_mid[i] <= '0; end
      for (int i = 0; i < N_DLP; i++) begin
        for (int k = 0; k < 4; k++) r_tgt[i][k] <= '0;
        r_txst[i] <= '0; r_rxst[i] <= '0; r_txpid[i] <= '0; r_rxpid[i] <= '0; r_d1k[i] <= '0;
      end
      for (int i = 0; i < 32; i++) r_d2i[i] <= '0;
      c_undec <= '0; c_dup <= '0; c_miss <= '0; c_d1 <= '0; c_d2 <= '0; r_oamerr <= '0;
    end else begin
      reg_ack <= 1'b0;
      // ----- direct writes from other blocks -----
      if (nid_wr)      r_node <= nid_val;
      if (ctl_line_wr) begin r_lmin <= ctl_line_min; r_lmax <= ctl_line_max; end
      if (tx_pid_inc)  r_txpid[tx_pid_inc_id] <= r_txpid[tx_pid_inc_id] + 8'd1;
      if (rx_pid_wr)   r_rxpid[rx_pid_wr_id]  <= rx_pid_wr_val;
      // ----- saturating error counters -----
      if (ev_undec  && c_undec != 8'hFF) c_undec <= c_undec + 8'd1;
      if (ev_dup    && c_dup   != 8'hFF) c_dup   <= c_dup   + 8'd1;
      if (ev_miss   && c_miss  != 8'hFF) c_miss  <= c_miss  + 8'd1;
      if (ev_d1miss && c_d1    != 8'hFF) c_d1    <= c_d1    + 8'd1;
      if (ev_d2miss && c_d2    != 8'hFF) c_d2    <= c_d2    + 8'd1;
      r_oamerr <= r_oamerr | ev_oam;
      // ----- register bus -----
      if (reg_rd || reg_wr) begin
        reg_ack    <= 1'b1;
        reg_rdata  <= rd_val;
        reg_status <= reg_wr ? wr_stat : rd_stat;
        if (reg_wr && wr_stat == RS_OK) begin
          case (reg_domain)
            DOM_DLL: begin
              if (win == 7'd0) begin
                case (reg_addr)
                  A_NODE_ID:    r_node  <= reg_wdata[4:0];
                  A_DLLCFG1:    r_cfg1  <= reg_wdata;
                  A_DLLCFG2:    r_cfg2  <= reg_wdata;
                  A_CNT_MIN:    r_cmin  <= reg_wdata[CNT_W-1:0];
                  A_CNT_MAX:    r_cmax  <= reg_wdata[CNT_W-1:0];
                  A_LINE_MIN:   r_lmin  <= reg_wdata;
                  A_LINE_MAX:   r_lmax  <= reg_wdata;
                  A_OAMERR:     r_oamerr <= (r_oamerr & ~reg_wdata[3:0]) | ev_oam;  // W1C
                  A_OAM_DEFTGT: r_deftgt <= reg_wdata[4:0];
                  default: begin end
                endcase
              end else if (win == W_MAP) begin
                case (word)
                  2'd0: r_mask[idx6[3:0]] <= reg_wdata[CNT_W-1:0];
                  2'd1: r_cmp[idx6[3:0]]  <= reg_wdata[CNT_W-1:0];
                  default: r_mid[idx6[3:0]] <= reg_wdata[5:0];
                endcase
              end else if (win == W_DMX1) begin
                r_d1k[reg_addr[5:0]] <= reg_wdata[10:0];
                r_d1v[reg_addr[5:0]] <= reg_wdata[11];
              end else if (win == W_DMX2) begin
                r_d2i[reg_addr[4:0]] <= reg_wdata[5:0];
                r_d2v[reg_addr[4:0]] <= reg_wdata[6];
              end
            end
            DOM_TXP: begin
              case (reg_addr)
                P_TGT0: r_tgt[reg_dlp][0] <= reg_wdata[4:0];
                P_TGT1: r_tgt[reg_dlp][1] <= reg_wdata[4:0];
                P_TGT2: r_tgt[reg_dlp][2] <= reg_wdata[4:0];
                P_TGT3: r_tgt[reg_dlp][3] <= reg_wdata[4:0];
                P_STYPE: r_txst[reg_dlp] <= reg_wdata[1:0];
                P_PID:   r_txpid[reg_dlp] <= reg_wdata[7:0];
                default: begin end
              endcase
            end
            DOM_RXP: begin
              case (reg_addr)
                P_STYPE: r_rxst[reg_dlp] <= reg_wdata[1:0];
                P_PID:   r_rxpid[reg_dlp] <= reg_wdata[7:0];
                default: begin end
              endcase
            end
            default: begin end
          endcase
        end
      end
    end
  end
endmodule
