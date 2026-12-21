`default_nettype none

// CAN 2.0 nominal bit-timing engine.
//
// V1.2 timing-closure architecture:
//   * CAN_BRP / CAN_SEG1 / CAN_SEG2 write staging registers.
//   * CAN_CTRL commits the staged configuration into runtime registers.
//   * The hot timing loop uses registered sample_target_q/end_target_q.
//   * sample_strobe and bit_boundary are only counter/target comparisons.
//   * Resynchronization updates the targets; it is not in the output compare
//     path.
//
// CAN timing model:
//   SYNC_SEG  = 1 TQ
//   sample    = end of PHASE_SEG1
//   bit end   = end of PHASE_SEG2
//   positive phase error -> lengthen PHASE_SEG1
//   negative phase error -> shorten PHASE_SEG2
//   correction magnitude <= SJW
//
// This block remains a timing layer, not a complete CAN controller.
module proto_can_timing (
    input  wire       clk,
    input  wire       rst_n,

    input  wire       brp_we,
    input  wire [7:0] brp_data,
    input  wire       seg1_we,
    input  wire [7:0] seg1_data,
    input  wire       seg2_we,
    input  wire [7:0] seg2_data,
    input  wire       ctrl_we,
    input  wire [7:0] ctrl_data,
    input  wire       arb_we,
    input  wire [7:0] arb_bits_m1_data,
    input  wire       clear_status,

    input  wire       tx_start,
    input  wire       rx_start,
    input  wire       stream_stop,
    input  wire       frame_mode,
    input  wire       frame_sync,
    input  wire       frame_arb,

    input  wire       bus_level,
    input  wire       bus_fall,
    input  wire       tx_level,

    output wire       can_enable,
    output wire       cfg_valid,
    output wire       bit_tick,
    output wire       bit_boundary,
    output wire       sample_strobe,
    output reg        sampled_bit,
    output wire       arbitration_lost_now,
    output wire [7:0] status,
    output reg  [7:0] last_phase_error
);

    // ---------------------------------------------------------------------
    // Staged firmware-visible configuration.
    // ---------------------------------------------------------------------
    reg [7:0] brp_m1;
    reg [3:0] prop_m1;
    reg [3:0] phase1_m1;
    reg [3:0] phase2_m2;
    reg [3:0] sjw_m1;
    reg [3:0] ctrl;
    reg [7:0] arb_bits_m1;

    wire [4:0] staged_prop_seg;
    wire [4:0] staged_phase1_seg;
    wire [4:0] staged_phase2_seg;
    wire [4:0] staged_sjw;
    wire [5:0] staged_sample_index;
    wire [5:0] staged_end_index;
    wire [5:0] staged_total_tq;
    wire       staged_cfg_valid;

    assign staged_prop_seg   = {1'b0, prop_m1}   + 5'd1;
    assign staged_phase1_seg = {1'b0, phase1_m1} + 5'd1;
    assign staged_phase2_seg = {1'b0, phase2_m2} + 5'd2;
    assign staged_sjw        = {1'b0, sjw_m1}    + 5'd1;

    // tq_index is 0-based:
    //   0                  = SYNC_SEG
    //   sample_index       = last TQ before sample point
    //   end_index          = last TQ of the bit
    assign staged_sample_index =
        {1'b0, staged_prop_seg} + {1'b0, staged_phase1_seg};

    assign staged_end_index =
        {1'b0, staged_prop_seg}
        + {1'b0, staged_phase1_seg}
        + {1'b0, staged_phase2_seg};

    assign staged_total_tq = staged_end_index + 6'd1;

    assign staged_cfg_valid =
        (staged_prop_seg   >= 5'd1) && (staged_prop_seg   <= 5'd8) &&
        (staged_phase1_seg >= 5'd1) && (staged_phase1_seg <= 5'd8) &&
        (staged_phase2_seg >= 5'd2) && (staged_phase2_seg <= 5'd8) &&
        (staged_sjw        >= 5'd1) && (staged_sjw        <= 5'd4) &&
        (staged_sjw <= staged_phase1_seg) &&
        (staged_sjw <= staged_phase2_seg) &&
        (staged_total_tq >= 6'd8) &&
        (staged_total_tq <= 6'd25);

    // ---------------------------------------------------------------------
    // Committed runtime configuration.
    //
    // These are the only timing-geometry values used while a stream runs.
    // Static staging fields no longer feed the hot timing path.
    // ---------------------------------------------------------------------
    reg [7:0] brp_active_m1;
    reg [4:0] nominal_sample_target;
    reg [4:0] nominal_end_target;
    reg [4:0] phase2_seg_r;
    reg [4:0] sjw_r;
    reg       cfg_valid_r;

    assign can_enable = ctrl[0];
    assign cfg_valid  = cfg_valid_r;

    // Reserved upper control bits are intentionally ignored.
    wire _unused_ctrl_reserved = 1'b0 && &{1'b0, ctrl_data[7:4]};

    // ---------------------------------------------------------------------
    // Runtime state.
    // ---------------------------------------------------------------------
    reg       active;
    reg       synced;
    reg       waiting_hard_sync;
    reg       tx_monitor_active;

    reg [7:0] brp_count;
    reg [4:0] tq_index;

    // Absolute targets for the current bit.
    // These replace phase1_extend / phase2_shorten.
    reg [4:0] sample_target_q;
    reg [4:0] end_target_q;

    // CAN permits only one synchronization within one bit time.
    reg       resync_used;

    reg [8:0] tx_wire_index;

    reg resync_seen;
    reg hard_sync_seen;
    reg arbitration_lost;

    // ---------------------------------------------------------------------
    // Hot timing path.
    //
    // This is intentionally small:
    //   BRP compare -> TQ expiry
    //   6-bit target compare -> sample/boundary
    // ---------------------------------------------------------------------
    wire tq_expire;

    assign tq_expire =
        active && (brp_count == brp_active_m1);

    assign sample_strobe =
        tq_expire && (tq_index == sample_target_q);

    assign bit_boundary =
        tq_expire && (tq_index == end_target_q);

    // tx_start is a synthetic first bit boundary. proto_stream already has
    // the first transmit byte available when it raises tx_start.
    assign bit_tick =
        (tx_start && can_enable && cfg_valid) || bit_boundary;

    // ---------------------------------------------------------------------
    // Resynchronization event classification.
    //
    // Resynchronization arithmetic only feeds the target registers.  It is
    // deliberately not part of sample_strobe / bit_boundary.
    //
    // Edges exactly on sample_target_q or end_target_q are treated as zero
    // phase error in this whole-TQ digital model and do not cause correction.
    // ---------------------------------------------------------------------
    wire resync_common;
    wire positive_edge;
    wire negative_edge;

    assign resync_common =
        can_enable &&
        cfg_valid &&
        ctrl[1] &&
        active &&
        synced &&
        !waiting_hard_sync &&
        !resync_used &&
        bus_fall &&
        sampled_bit &&
        !tx_start;

    // Positive phase error: edge is late relative to SYNC and before sample.
    // A transmitter already driving dominant ignores this positive edge.
    assign positive_edge =
        resync_common &&
        (tq_index != 5'd0) &&
        (tq_index < sample_target_q) &&
        !(tx_monitor_active && (tx_level == 1'b0));

    // Negative phase error: edge is after the sample point but before bit end.
    assign negative_edge =
        resync_common &&
        (tq_index > sample_target_q) &&
        (tq_index < end_target_q);

    reg [4:0] positive_error_mag;
    reg [4:0] negative_error_mag;
    reg [4:0] negative_future_room;
    reg [4:0] phase2_short_limit;
    reg [4:0] positive_adjust;
    reg [4:0] negative_adjust;

    always @(*) begin
        // Positive error is measured from the expected SYNC position.
        positive_error_mag = tq_index;

        // Negative error is the distance from the observed edge to the
        // currently scheduled bit end. No +1 is used: an edge one TQ before
        // bit end has a magnitude of exactly one TQ.
        if (end_target_q > tq_index)
            negative_error_mag = end_target_q - tq_index;
        else
            negative_error_mag = 5'd0;

        // If the edge is being processed on a TQ-expiry clock, tq_index will
        // advance on this same clock edge. Keep the new end target at or ahead
        // of that next index so the boundary cannot be moved behind the
        // counter and missed.
        negative_future_room = negative_error_mag;
        if (tq_expire && (negative_future_room != 5'd0))
            negative_future_room = negative_future_room - 5'd1;

        // Preserve at least one TQ of PHASE_SEG2 after shortening.
        if (phase2_seg_r > 5'd1)
            phase2_short_limit = phase2_seg_r - 5'd1;
        else
            phase2_short_limit = 5'd0;

        if (positive_error_mag > sjw_r)
            positive_adjust = sjw_r;
        else
            positive_adjust = positive_error_mag;

        if (negative_error_mag > sjw_r)
            negative_adjust = sjw_r;
        else
            negative_adjust = negative_error_mag;

        if (negative_adjust > phase2_short_limit)
            negative_adjust = phase2_short_limit;

        if (negative_adjust > negative_future_room)
            negative_adjust = negative_future_room;
    end

    // ---------------------------------------------------------------------
    // Arbitration monitor.
    // ---------------------------------------------------------------------
    assign arbitration_lost_now =
        sample_strobe &&
        tx_monitor_active &&
        (frame_mode ? frame_arb : (ctrl[3] && tx_wire_index <= {1'b0, arb_bits_m1})) &&
        (tx_level == 1'b1) &&
        (bus_level == 1'b0);

    assign status = {
        waiting_hard_sync,   // [7]
        arbitration_lost,    // [6]
        hard_sync_seen,      // [5]
        resync_seen,         // [4]
        sampled_bit,         // [3]
        cfg_valid,           // [2]
        synced,              // [1]
        active               // [0]
    };

    // ---------------------------------------------------------------------
    // Sequential state.
    // ---------------------------------------------------------------------
    always @(posedge clk) begin
        if (!rst_n) begin
            // Staged reset geometry:
            // clocks/TQ=1, PROP=1, PH1=4, PH2=2, SJW=1.
            brp_m1      <= 8'd0;
            prop_m1     <= 4'd0;
            phase1_m1   <= 4'd3;
            phase2_m2   <= 4'd0;
            sjw_m1      <= 4'd0;
            ctrl        <= 4'b0000;
            arb_bits_m1 <= 8'd0;

            // Matching committed reset geometry:
            // sample target = 1 + 4 = 5
            // end target    = 1 + 4 + 2 = 7
            brp_active_m1       <= 8'd0;
            nominal_sample_target <= 5'd5;
            nominal_end_target    <= 5'd7;
            phase2_seg_r          <= 5'd2;
            sjw_r                 <= 5'd1;
            cfg_valid_r           <= 1'b1;

            active            <= 1'b0;
            synced            <= 1'b0;
            waiting_hard_sync <= 1'b0;
            tx_monitor_active <= 1'b0;

            brp_count       <= 8'd0;
            tq_index        <= 5'd0;
            sample_target_q <= 5'd5;
            end_target_q    <= 5'd7;
            resync_used     <= 1'b0;
            tx_wire_index   <= 9'd0;

            sampled_bit      <= 1'b1;
            resync_seen      <= 1'b0;
            hard_sync_seen   <= 1'b0;
            arbitration_lost <= 1'b0;
            last_phase_error <= 8'h00;
        end else begin
            // -------------------------------------------------------------
            // Staging-register writes.
            // -------------------------------------------------------------
            if (brp_we)
                brp_m1 <= brp_data;

            if (seg1_we) begin
                prop_m1   <= seg1_data[7:4];
                phase1_m1 <= seg1_data[3:0];
            end

            if (seg2_we) begin
                phase2_m2 <= seg2_data[7:4];
                sjw_m1    <= seg2_data[3:0];
            end

            if (arb_we)
                arb_bits_m1 <= arb_bits_m1_data;

            // CAN_CTRL is the configuration commit point.
            if (ctrl_we) begin
                brp_active_m1        <= brp_m1;
                nominal_sample_target <= staged_sample_index[4:0];
                nominal_end_target    <= staged_end_index[4:0];
                phase2_seg_r          <= staged_phase2_seg;
                sjw_r                 <= staged_sjw;
                cfg_valid_r           <= staged_cfg_valid;
                ctrl                  <= ctrl_data[3:0];

                // Also prime current targets with the committed geometry.
                sample_target_q <= staged_sample_index[4:0];
                end_target_q    <= staged_end_index[4:0];

                if (!ctrl_data[0]) begin
                    active            <= 1'b0;
                    synced            <= 1'b0;
                    waiting_hard_sync <= 1'b0;
                    tx_monitor_active <= 1'b0;
                    brp_count         <= 8'd0;
                    tq_index          <= 5'd0;
                    resync_used       <= 1'b0;
                end
            end

            if (clear_status) begin
                resync_seen      <= 1'b0;
                hard_sync_seen   <= 1'b0;
                arbitration_lost <= 1'b0;
                last_phase_error <= 8'h00;
            end

            if (sample_strobe)
                sampled_bit <= bus_level;

            if (arbitration_lost_now) begin
                arbitration_lost  <= 1'b1;
                tx_monitor_active <= 1'b0;
            end

            // -------------------------------------------------------------
            // Timing-engine lifecycle.
            // Priority: stop > TX start > RX hard sync > RX arm > run.
            // -------------------------------------------------------------
            if (stream_stop) begin
                active            <= 1'b0;
                synced            <= 1'b0;
                waiting_hard_sync <= 1'b0;
                tx_monitor_active <= 1'b0;

                brp_count       <= 8'd0;
                tq_index        <= 5'd0;
                sample_target_q <= nominal_sample_target;
                end_target_q    <= nominal_end_target;
                resync_used     <= 1'b0;
            end else if (tx_start && can_enable && cfg_valid) begin
                active            <= 1'b1;
                synced            <= 1'b1;
                waiting_hard_sync <= 1'b0;
                tx_monitor_active <= 1'b1;

                brp_count       <= 8'd0;
                tq_index        <= 5'd0;
                sample_target_q <= nominal_sample_target;
                end_target_q    <= nominal_end_target;
                resync_used     <= 1'b0;
                tx_wire_index   <= 9'd0;
            end else if (
                can_enable &&
                cfg_valid &&
                bus_fall &&
                (frame_sync || waiting_hard_sync || (rx_start && ctrl[2] && !frame_mode))
            ) begin
                // Hard synchronization: restart the bit time at SOF.
                active            <= 1'b1;
                synced            <= 1'b1;
                waiting_hard_sync <= 1'b0;
                tx_monitor_active <= 1'b0;

                brp_count       <= 8'd0;
                tq_index        <= 5'd0;
                sample_target_q <= nominal_sample_target;
                end_target_q    <= nominal_end_target;

                // Hard sync consumes the synchronization opportunity for this
                // bit. It is cleared at the next bit boundary.
                resync_used      <= 1'b1;
                tx_wire_index    <= 9'd0;
                hard_sync_seen   <= 1'b1;
                last_phase_error <= 8'h00;
            end else if (rx_start && can_enable && cfg_valid) begin
                tx_monitor_active <= 1'b0;
                tx_wire_index     <= 9'd0;

                brp_count       <= 8'd0;
                tq_index        <= 5'd0;
                sample_target_q <= nominal_sample_target;
                end_target_q    <= nominal_end_target;
                resync_used     <= 1'b0;

                if (ctrl[2] && !frame_mode) begin
                    active            <= 1'b0;
                    synced            <= 1'b0;
                    waiting_hard_sync <= 1'b1;
                end else begin
                    active            <= 1'b1;
                    synced            <= 1'b1;
                    waiting_hard_sync <= 1'b0;
                end
            end else if (active && can_enable && cfg_valid) begin
                // ---------------------------------------------------------
                // Base TQ progression.
                // ---------------------------------------------------------
                if (tq_expire) begin
                    brp_count <= 8'd0;

                    if (bit_boundary) begin
                        tq_index        <= 5'd0;
                        sample_target_q <= nominal_sample_target;
                        end_target_q    <= nominal_end_target;

                        // Exactly one synchronization is permitted per bit.
                        resync_used <= 1'b0;

                        if (tx_monitor_active)
                            tx_wire_index <= tx_wire_index + 1'b1;
                    end else begin
                        tq_index <= tq_index + 5'd1;
                    end
                end else begin
                    brp_count <= brp_count + 1'b1;
                end

                // ---------------------------------------------------------
                // Resynchronization target updates.
                //
                // These register writes do not feed the current-cycle
                // sample_strobe or bit_boundary combinationally.
                // ---------------------------------------------------------
                if (positive_edge) begin
                    sample_target_q <=
                        sample_target_q + positive_adjust;
                    end_target_q <=
                        end_target_q + positive_adjust;

                    resync_used      <= 1'b1;
                    resync_seen      <= 1'b1;
                    last_phase_error <= {3'b000, positive_error_mag};
                end else if (negative_edge) begin
                    if (negative_adjust != 5'd0)
                        end_target_q <=
                            end_target_q - negative_adjust;

                    resync_used <= 1'b1;
                    resync_seen <= 1'b1;

                    // Two's-complement signed whole-TQ phase error.
                    last_phase_error <=
                        (~{3'b000, negative_error_mag}) + 8'd1;
                end
            end
        end
    end

endmodule

`default_nettype wire

`default_nettype none
`include "proto_isa.vh"

// One blocking Classical CAN transfer. Kept with the CAN timing layer so
// existing explicit simulation and Tiny Tapeout source lists still work.
// The CPU holds options, tx_cmd and base stable through completion.
// All parsing, stuffing and CRC decisions follow the *observed* wire.
// The same parser thus remains in sync when a transmitter loses arbitration.
module proto_can_frame (
    input  wire        clk, rst_n, start, tx_cmd,
    input  wire [7:0]  options, base,
    input  wire        cfg_ok, crc_ok,
    output wire        tx_start, rx_start, hard_sync, arb_field,
    input  wire        lost_now, bit_tick, sample, last_bit,
    input  wire        bus_bit, bus_fall, tx_bit,
    output wire        line_we,
    output reg         line_bit,
    output wire        stuff_step,
    input  wire        stuff_due, stuff_error,
    output wire        crc_step,
    input  wire [14:0] crc,
    output wire        req, we,
    output wire [7:0]  addr, wdata,
    input  wire [7:0]  tx_byte,
    input  wire [6:0]  capture,
    input  wire        boundary,
    output reg  [7:0]  status,
    output wire        done
);
    localparam [3:0] IDLE=0, PRIME=1, WAIT_BUS=2, SOF=3, HEADER=4,
                     DATA=5, CHECK=6, CRC_DEL=7, ACK=8, ACK_DEL=9,
                     EOF_BITS=10, GAP=11, ERROR_FLAG=12, ERROR_DEL=13,
                     RECOVER=14, FINISH=15;
    reg [3:0] phase;
    reg [5:0] pos;                  // header bit number, then payload bit 0..7
    reg [3:0] left;                 // CRC/trailer/error/idle counter
    reg [3:0] dlc;
    reg       ide, rtr, sending, crc_bad, lost, valid, ack_seen;
    reg [7:0] result;
    reg [7:0] tec, rec;
    reg       bus_off, flag_passive;
    reg [11:0] budget;
    reg [6:0] recovery_groups;
    reg [3:0] offset;
    reg [1:0] overloads;

    wire silent = !tx_cmd && options[7];
    wire recovering = !tx_cmd && options == 8'h80;
    wire passive = tec[7] || rec[7];
    always @(*) begin
        case (options[1:0])
            2'd0: status = result;
            2'd1: status = tec;
            2'd2: status = rec;
            default: status = {3'b000, ack_seen, valid, lost, passive, bus_off};
        endcase
    end

    // Free-running nominal bit times qualify idle before TX or RX. A pending
    // peer SOF has priority over our own launch. The timing block restarts at
    // that exact synchronized falling edge, without waiting for the next TQ.
    wire armed = (phase == WAIT_BUS) && (left == 0);
    assign rx_start = (phase == PRIME);
    assign tx_start = armed && tx_cmd && bus_bit && boundary;
    assign hard_sync = armed && bus_fall;
    assign done = (phase == FINISH);
    wire header = (phase == HEADER);
    wire body = header || (phase == DATA);
    wire last_header = ide ? (pos == 37) : (pos == 17);
    wire dlc_field = header && (ide ? (pos >= 34) : (pos >= 14));
    wire [3:0] length = {dlc[2:0], bus_bit};
    wire stuffing = (phase == SOF) || body || (phase == CHECK) ||
                    ((phase == CRC_DEL) && stuff_due);
    assign stuff_step = sample && stuffing;
    wire logical_bit = stuff_step && !stuff_due;
    assign crc_step = logical_bit && (phase != CHECK);
    // Positions 11,12 are RTR/SRR and IDE. Extended RTR is position 31.
    assign arb_field = header && !stuff_due && (ide ? (pos <= 31) : (pos <= 12));

    // The descriptor holds the arbitration/control field MSB first, with
    // padding to the next byte, followed by zero to eight whole data bytes.
    // Read ahead on bit 0 and write on the last bit (at least bit 1).
    // TX also captures the bus at X+16, so a losing TX can be retried.
    wire byte_end = (pos[2:0] == 7) || (header && last_header);
    wire prefetch = sending && logical_bit && body && (pos[2:0] == 0);
    assign we = logical_bit && body && byte_end;
    assign req = (rx_start && tx_cmd) || prefetch || we;
    assign addr = base + {4'b0,offset} +
                  (we && tx_cmd ? 8'd16 : (prefetch ? 8'd1 : 8'd0));
    wire [7:0] received = {capture,bus_bit};
    assign wdata = header && last_header ?
                   (ide ? {received[5:0],2'b00} : {received[1:0],6'b0}) : received;

    // Registered GPIO updates only at bit boundaries, except idle release.
    // A pending stuff bit after the final CRC bit precedes the delimiter.
    assign line_we = (phase == PRIME) || done || (bit_tick && phase != IDLE);
    always @(*) begin
        line_bit = 1'b1;
        if (tx_start)
            line_bit = 1'b0;
        else if (sending && stuffing && stuff_due)
            line_bit = ~last_bit;
        else if (sending && body)
            line_bit = tx_byte[~pos[2:0]];
        else if (sending && phase == CHECK)
            line_bit = crc[left];
        else if (!sending && phase == ACK && !crc_bad && !silent)
            line_bit = 1'b0;
        else if (phase == ERROR_FLAG && !flag_passive)
            line_bit = 1'b0;
    end

    // Overload uses the same six-bit flag and eight-bit delimiter. Bound
    // the response even if a faulty peer keeps initiating more overloads.
    wire overload = !bus_bit && ((phase == GAP && left > 1) ||
                    (phase == ERROR_DEL && left == 1) ||
                    (phase == EOF_BITS && !sending && left == 1));

    // Errors that require an immediate flag. CRC errors have a deferred
    // reaction after ACK delimiter. A dominant ACK is expected by a sender.
    reg [7:0] violation;
    always @(*) begin
        violation = `CAN_OK;
        if (stuffing && stuff_error)
            violation = `CAN_STUFF_ERR;
        else if (sending && stuffing && !lost_now && (tx_bit != bus_bit))
            violation = `CAN_BIT_ERR;
        else if (phase == SOF && bus_bit)
            violation = `CAN_FORM_ERR;
        else if (header && !stuff_due &&
                 ((pos == 12 && bus_bit && !rtr) ||
                  (bus_bit && (ide ? (pos == 32 || pos == 33) : pos == 13))))
            violation = `CAN_FORM_ERR;
        else if (((phase == CRC_DEL && !stuff_due) || phase == ACK_DEL ||
                  (phase == EOF_BITS && (sending || left != 1))) && !bus_bit)
            violation = `CAN_FORM_ERR;
        else if (phase == ACK && sending && bus_bit)
            violation = `CAN_ACK_ERR;
        else if (phase == ACK && !sending && !silent && !crc_bad && bus_bit)
            violation = `CAN_BIT_ERR;
        else if (phase == ACK_DEL && crc_bad)
            violation = `CAN_CRC_ERR;
    end

    always @(posedge clk) begin
        if (!rst_n) begin
            phase <= IDLE;
            result <= `CAN_OK;
            lost <= 0;
            valid <= 0;
            ack_seen <= 0;
            tec <= 0;
            rec <= 0;
            bus_off <= 0;
            sending <= 0;
            flag_passive <= 0;
            pos <= 0;
            left <= 0;
            ide <= 0;
            rtr <= 0;
            dlc <= 0;
            crc_bad <= 0;
            budget <= 0;
            recovery_groups <= 0;
            offset <= 0;
            overloads <= 0;
        end else if (start) begin
            sending <= 0;
            lost <= 0;
            valid <= 0;
            ack_seen <= 0;
            crc_bad <= 0;
            ide <= 0;
            rtr <= 0;
            dlc <= 0;
            pos <= 0;
            offset <= 0;
            overloads <= 0;
            left <= 11;
            budget <= recovering ? 12'd2048 : {options[6:0],5'b0};
            recovery_groups <= 0;
            if (!cfg_ok || (!recovering && !crc_ok) ||
                (recovering && !bus_off) || (!recovering && base > (tx_cmd ? 8'he0 : 8'hf0))) begin
                result <= `CAN_BAD_CFG;
                phase <= FINISH;
            end else if (bus_off && !recovering) begin
                result <= `CAN_BUS_OFF;
                phase <= FINISH;
            end else begin
                result <= `CAN_OK;
                phase <= PRIME;
            end
        end else begin
            if (phase == FINISH)
                phase <= IDLE;
            else if (phase == PRIME)
                phase <= recovering ? RECOVER : WAIT_BUS;
            else if (tx_start || hard_sync) begin
                sending <= tx_start;
                lost <= tx_cmd && !tx_start;
                phase <= SOF;
            end else if (sample && phase != IDLE) begin
                if (overload) begin
                    if (valid || phase == EOF_BITS) result <= `CAN_OVERLOAD;
                    if (phase == EOF_BITS) begin
                        valid <= 1;
                        if (!silent && rec != 0) rec <= rec > 127 ? 8'd127 : rec - 1'b1;
                    end
                    if (overloads == 2 || bus_off) phase <= FINISH;
                    else begin
                        flag_passive <= silent;
                        overloads <= overloads + 1'b1;
                        phase <= ERROR_FLAG;
                        left <= 6;
                    end
                end else if (violation != `CAN_OK) begin
                    result <= violation;
                    flag_passive <= passive || silent;
                    phase <= ERROR_FLAG;
                    left <= 6;
                    if (sending) begin
                        // Passive transmitter without a peer must not go
                        // bus-off solely from repeated unacknowledged sends.
                        if (!(passive && violation == `CAN_ACK_ERR)) begin
                            if (tec >= 248) begin
                                tec <= 255;
                                bus_off <= 1;
                            end else tec <= tec + 8;
                        end
                    end else if (!silent && rec != 255)
                        rec <= rec + 1'b1;
                end else if (stuffing && stuff_due) begin
                    // Dropped by u_bitstuff_rx. No logical state advances.
                end else case (phase)
                    WAIT_BUS, RECOVER: begin
                        budget <= budget - 1'b1;
                        if (phase == RECOVER && bus_bit && left == 1 && recovery_groups == 127) begin
                            tec <= 0;
                            rec <= 0;
                            bus_off <= 0;
                            phase <= FINISH;
                        end else if (budget == 1) begin
                            result <= `CAN_TIMEOUT;
                            phase <= FINISH;
                        end else if (!bus_bit)
                            left <= 11;
                        else if (phase == RECOVER && left == 1) begin
                            recovery_groups <= recovery_groups + 1'b1;
                            left <= 11;
                        end else if (left != 0)
                            left <= left - 1'b1;
                    end
                    SOF: phase <= HEADER;
                    HEADER, DATA: begin
                        if (lost_now) begin
                            lost <= 1;
                            sending <= 0;
                        end
                        if (byte_end) offset <= offset + 1'b1;
                        if (header) begin
                            pos <= pos + 1'b1;
                            if (pos == 11 || pos == 31) rtr <= bus_bit;
                            if (pos == 12) ide <= bus_bit;
                            if (dlc_field) dlc <= length;
                            if (last_header) begin
                                pos <= 0;
                                if (rtr || length == 0) begin
                                    phase <= CHECK;
                                    left <= 14;
                                end else begin
                                    phase <= DATA;
                                    dlc <= (length > 8) ? 4'd8 : length;
                                end
                            end
                        end else if (byte_end) begin
                            pos <= 0;
                            dlc <= dlc - 1'b1;
                            if (dlc == 1) begin
                                phase <= CHECK;
                                left <= 14;
                            end
                        end else pos <= pos + 1'b1;
                    end
                    CHECK: begin
                        if (bus_bit != crc[left]) crc_bad <= 1;
                        if (left == 0) phase <= CRC_DEL;
                        else left <= left - 1'b1;
                    end
                    CRC_DEL: phase <= ACK;
                    ACK: begin
                        ack_seen <= !bus_bit;
                        phase <= ACK_DEL;
                    end
                    ACK_DEL: begin
                        phase <= EOF_BITS;
                        left <= 7;
                    end
                    EOF_BITS: begin
                        if (left == 1) begin
                            valid <= 1;
                            result <= lost ? `CAN_LOST : `CAN_OK;
                            if (sending && tec != 0) tec <= tec - 1'b1;
                            if (!sending && !silent && rec != 0)
                                rec <= rec > 127 ? 8'd127 : rec - 1'b1;
                            phase <= GAP;
                            left <= 3;
                        end else left <= left - 1'b1;
                    end
                    ERROR_FLAG: begin
                        if (left == 1) begin
                            phase <= ERROR_DEL;
                            left <= 8;
                            budget <= 64;
                        end else left <= left - 1'b1;
                    end
                    ERROR_DEL: begin
                        budget <= budget - 1'b1;
                        if (budget == 1) phase <= FINISH;
                        else if (!bus_bit) left <= 8;
                        else if (left == 1) begin
                            phase <= GAP;
                            left <= 3;
                        end else left <= left - 1'b1;
                    end
                    GAP: begin
                        if (left == 1) phase <= FINISH;
                        else left <= left - 1'b1;
                    end
                    default: phase <= FINISH;
                endcase
            end
        end
    end
endmodule

`default_nettype wire
