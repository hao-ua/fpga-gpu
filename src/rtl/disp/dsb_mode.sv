// dsb_mode — board B display: the mode controller.
// Mode change: stop the reader and hold the pixel domain in reset (run = 0, the screen goes dark), wait until no
// read is outstanding, ask the video MMCM for the target mode (vm_req / tgt), wait for its answer, load the mode's
// timing (tim), restart. After reset the default mode is set the same way. A request with an id the build does not
// have, a request while busy and an MMCM that does not lock are counted in st_mode_err.
`default_nettype none
module dsb_mode #(
    parameter int DEFAULT_MODE = 1,                 // 800x600
    parameter bit SIM_MODE4    = 1'b0               // accept mode ids 5, 6 (64x48 / 80x40 simulation test modes)
)(
    input  wire        clk, rst,
    // mode control
    input  wire        set_mode,                    // pulse; accepted when !mode_busy
    input  wire [2:0]  set_mode_id,
    output wire        mode_busy,
    output reg         mode_done,                   // pulse: a requested change finished, mode_ok = result
    output reg         mode_ok,
    output reg  [2:0]  cur_mode,
    output wire        video_on,                    // pixel domain running
    output reg         run,
    output reg  [97:0] tim,                         // vm_timing() of the running mode
    // the reader and the video MMCM
    input  wire        scan_idle,
    output reg         vm_req,
    output reg  [2:0]  tgt,
    input  wire        vm_busy, vm_done, vm_ok,
    // status
    output reg  [31:0] st_mode_ok,                  // completed mode changes (incl. the boot one)
    output reg  [31:0] st_mode_err                  // rejected id, request while busy, MMCM not locked
);
`include "video_modes.svh"

    typedef enum logic [2:0] {M_BOOT, M_IDLE, M_STOP, M_DRP, M_START} ms_t;
    ms_t        ms;
    reg  [4:0]  settle;
    wire        id_ok = (set_mode_id < 3'd5) || (SIM_MODE4 && (set_mode_id == 3'd5 || set_mode_id == 3'd6));
    assign mode_busy = (ms != M_IDLE);
    assign video_on  = run;

    always @(posedge clk) begin
        mode_done <= 1'b0; vm_req <= 1'b0;
        if (rst) begin
            ms <= M_BOOT; run <= 1'b0; tgt <= 3'(DEFAULT_MODE); cur_mode <= 3'(VM_STATIC_MODE);
            tim <= vm_timing(3'(VM_STATIC_MODE)); mode_ok <= 1'b0; settle <= 0; st_mode_ok <= 0; st_mode_err <= 0;
        end else begin
            if (set_mode && ms != M_IDLE) st_mode_err <= st_mode_err + 1;
            case (ms)
                M_BOOT: begin tgt <= 3'(DEFAULT_MODE); settle <= 0; ms <= M_STOP; end
                M_IDLE: if (set_mode) begin
                    if (id_ok) begin tgt <= set_mode_id; settle <= 0; ms <= M_STOP; end
                    else begin mode_done <= 1'b1; mode_ok <= 1'b0; st_mode_err <= st_mode_err + 1; end
                end
                M_STOP: begin                         // reader stopped, pixel domain in reset
                    run <= 1'b0;
                    if (settle != 5'd31) settle <= settle + 5'd1;
                    else if (scan_idle && !vm_busy) begin vm_req <= 1'b1; ms <= M_DRP; end
                end
                M_DRP: if (vm_done) begin
                    if (vm_ok) begin tim <= vm_timing(tgt); cur_mode <= tgt; ms <= M_START; end
                    else begin mode_done <= 1'b1; mode_ok <= 1'b0; st_mode_err <= st_mode_err + 1; ms <= M_IDLE; end
                end
                M_START: begin run <= 1'b1; mode_ok <= 1'b1; mode_done <= 1'b1; st_mode_ok <= st_mode_ok + 1; ms <= M_IDLE; end
                default: ms <= M_IDLE;
            endcase
        end
    end
endmodule
`default_nettype wire
