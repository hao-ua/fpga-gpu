// lap_pkg — state codes shared by link_a_port's parts.
package lap_pkg;
    // credit sync: flush SYNC (id 0) to send / sent, SYNC k to send / sent, synchronised
    typedef enum logic [2:0] {Y_FLUSH, Y_FLUSH_W, Y_SYNC, Y_SYNC_W, Y_OK} yst_t;
    // RX parser: header, STATUS words, EVENT words, skipped words, READ_DATA prefix / stream / padding, CREDIT, RCREDIT
    typedef enum logic [3:0] {R_HDR, R_STAT, R_EV, R_SKIP, R_RDH, R_RDS, R_RDP, R_CRED, R_RCRED} rst_t;
endpackage
