module sram_cache_fsm_controller #(
    parameter ADDR_WIDTH   = 32,
    parameter INDEX_BITS   = 10,
    parameter OFFSET_BITS  = 4,
    parameter TAG_BITS     = ADDR_WIDTH - INDEX_BITS - OFFSET_BITS, // 18
    parameter NUM_BLOCKS   = (1 << INDEX_BITS),                    // 1024
    parameter BLOCK_BITS   = 128,
    parameter WORD_BITS    = 32
)(
    input  wire                      clk,
    input  wire                      rst_n,

    // Processor <-> Cache interface 
    input  wire                      cpu_valid,
    input  wire                      cpu_read_write,  // 0 = read, 1 = write
    input  wire [ADDR_WIDTH-1:0]     cpu_addr,
    input  wire [WORD_BITS-1:0]      cpu_wdata,
    output reg  [WORD_BITS-1:0]      cpu_rdata,
    output reg                      cpu_ready,

    // Cache <-> Memory interface 
    output reg                      mem_valid,
    output reg                      mem_read_write,
    output reg  [ADDR_WIDTH-1:0]    mem_addr,
    output reg  [BLOCK_BITS-1:0]    mem_wdata,
    input  wire [BLOCK_BITS-1:0]    mem_rdata,
    input  wire                      mem_ready
);

    
    // State encoding
 
    localparam IDLE        = 3'd0;
    localparam TAG_LOOKUP  = 3'd1; // waiting one cycle for SRAM read latency
    localparam COMPARE_TAG = 3'd2;
    localparam WRITE_BACK  = 3'd3;
    localparam ALLOCATE    = 3'd4;
    localparam FINISH      = 3'd5; // completes access after an Allocate

    reg [2:0] state, next_state;

    // Latched request (stable across the whole multi-cycle sequence)
    reg [ADDR_WIDTH-1:0] addr_r;
    reg                  rw_r;
    reg [WORD_BITS-1:0]  wdata_r;

    wire [TAG_BITS-1:0]   r_tag   = addr_r[ADDR_WIDTH-1 -: TAG_BITS];
    wire [INDEX_BITS-1:0] index_r = addr_r[OFFSET_BITS +: INDEX_BITS];
    wire [1:0]            r_wordsel = addr_r[3:2];

    
    // Synchronous, single-port SRAM-style storage arrays
  
    reg [TAG_BITS-1:0]   tag_mem   [0:NUM_BLOCKS-1];
    reg                   valid_mem[0:NUM_BLOCKS-1];
    reg                   dirty_mem[0:NUM_BLOCKS-1];
    reg [BLOCK_BITS-1:0]  data_mem [0:NUM_BLOCKS-1];

    // Registered read outputs: valid ONE CYCLE after rd_en/rd_index are driven : this is the real SRAM read latency.
    reg [TAG_BITS-1:0]   tag_q;
    reg                   valid_q;
    reg                   dirty_q;
    reg [BLOCK_BITS-1:0]  data_q;

    // Read port (driven combinationally, sampled at the next posedge)
    reg                   rd_en;
    reg [INDEX_BITS-1:0]  rd_index;

    // Write port (driven combinationally, applied at the next posedge)
    reg                   wr_en;
    reg [INDEX_BITS-1:0]  wr_index;
    reg [TAG_BITS-1:0]    wr_tag;
    reg                   wr_valid;
    reg                   wr_dirty;
    reg [BLOCK_BITS-1:0]  wr_data;

    // Buffer holding the block just fetched from memory during Allocate
    reg [BLOCK_BITS-1:0] alloc_buf;

    wire hit = valid_q && (tag_q == r_tag);

    integer i;

 
    // Sequential: SRAM arrays, registered read outputs, state, latches
    
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state     <= IDLE;
            addr_r    <= {ADDR_WIDTH{1'b0}};
            rw_r      <= 1'b0;
            wdata_r   <= {WORD_BITS{1'b0}};
            tag_q     <= {TAG_BITS{1'b0}};
            valid_q   <= 1'b0;
            dirty_q   <= 1'b0;
            data_q    <= {BLOCK_BITS{1'b0}};
            alloc_buf <= {BLOCK_BITS{1'b0}};
            for (i = 0; i < NUM_BLOCKS; i = i + 1) begin
                tag_mem[i]   <= {TAG_BITS{1'b0}};
                valid_mem[i] <= 1'b0;
                dirty_mem[i] <= 1'b0;
                data_mem[i]  <= {BLOCK_BITS{1'b0}};
            end
        end else begin
            state <= next_state;

            if (state == IDLE && cpu_valid) begin
                addr_r  <= cpu_addr;
                rw_r    <= cpu_read_write;
                wdata_r <= cpu_wdata;
            end

            // Synchronous SRAM read: 1-cycle latency
            if (rd_en) begin
                tag_q   <= tag_mem[rd_index];
                valid_q <= valid_mem[rd_index];
                dirty_q <= dirty_mem[rd_index];
                data_q  <= data_mem[rd_index];
            end

            // Synchronous SRAM write
            if (wr_en) begin
                tag_mem[wr_index]   <= wr_tag;
                valid_mem[wr_index] <= wr_valid;
                dirty_mem[wr_index] <= wr_dirty;
                data_mem[wr_index]  <= wr_data;
            end

            // Capture the freshly-fetched block from memory
            if (state == ALLOCATE && mem_ready)
                alloc_buf <= mem_rdata;
        end
    end

   
    // Combinational: next-state, SRAM port control, CPU/memory outputs
   
    always @(*) begin
        next_state = state;

        rd_en    = 1'b0;
        rd_index = {INDEX_BITS{1'b0}};

        wr_en    = 1'b0;
        wr_index = {INDEX_BITS{1'b0}};
        wr_tag   = {TAG_BITS{1'b0}};
        wr_valid = 1'b0;
        wr_dirty = 1'b0;
        wr_data  = {BLOCK_BITS{1'b0}};

        cpu_ready      = 1'b0;
        cpu_rdata      = {WORD_BITS{1'b0}};
        mem_valid      = 1'b0;
        mem_read_write = 1'b0;
        mem_addr       = {ADDR_WIDTH{1'b0}};
        mem_wdata      = {BLOCK_BITS{1'b0}};

        case (state)
            IDLE: begin
                if (cpu_valid) begin
                    // Kick off the synchronous tag/data lookup a cycle early
                    rd_en      = 1'b1;
                    rd_index   = cpu_addr[OFFSET_BITS +: INDEX_BITS];
                    next_state = TAG_LOOKUP;
                end
            end

            TAG_LOOKUP: begin
                // Nothing to do but wait: tag_q/valid_q/dirty_q/data_q become valid at the NEXT clock edge.
                next_state = COMPARE_TAG;
            end

            COMPARE_TAG: begin
                if (hit) begin
                    cpu_ready = 1'b1;
                    if (!rw_r) begin
                        case (r_wordsel)
                            2'b00: cpu_rdata = data_q[31:0];
                            2'b01: cpu_rdata = data_q[63:32];
                            2'b10: cpu_rdata = data_q[95:64];
                            2'b11: cpu_rdata = data_q[127:96];
                        endcase
                    end else begin
                        // Write hit: read-modify-write the word, set dirty
                        wr_en    = 1'b1;
                        wr_index = index_r;
                        wr_tag   = tag_q;
                        wr_valid = 1'b1;
                        wr_dirty = 1'b1;
                        wr_data  = data_q;
                        case (r_wordsel)
                            2'b00: wr_data[31:0]   = wdata_r;
                            2'b01: wr_data[63:32]  = wdata_r;
                            2'b10: wr_data[95:64]  = wdata_r;
                            2'b11: wr_data[127:96] = wdata_r;
                        endcase
                    end
                    next_state = IDLE;
                end else if (valid_q && dirty_q) begin
                    next_state = WRITE_BACK;
                end else begin
                    next_state = ALLOCATE;
                end
            end

            WRITE_BACK: begin
                mem_valid      = 1'b1;
                mem_read_write = 1'b1;
                mem_addr       = {tag_q, index_r, {OFFSET_BITS{1'b0}}};
                mem_wdata      = data_q;
                if (mem_ready)
                    next_state = ALLOCATE;
            end

            ALLOCATE: begin
                mem_valid      = 1'b1;
                mem_read_write = 1'b0;
                mem_addr       = {r_tag, index_r, {OFFSET_BITS{1'b0}}};
                if (mem_ready) begin
                    // Write the newly-fetched block into the SRAM arrays
                    wr_en    = 1'b1;
                    wr_index = index_r;
                    wr_tag   = r_tag;
                    wr_valid = 1'b1;
                    wr_dirty = 1'b0;
                    wr_data  = mem_rdata;
                    next_state = FINISH;
                end
            end

            FINISH: begin
                // Complete the original CPU access from the buffered block : never re-reading the SRAM line we just wrote (avoids a same-cycle read-after-write hazard).
                cpu_ready = 1'b1;
                if (!rw_r) begin
                    case (r_wordsel)
                        2'b00: cpu_rdata = alloc_buf[31:0];
                        2'b01: cpu_rdata = alloc_buf[63:32];
                        2'b10: cpu_rdata = alloc_buf[95:64];
                        2'b11: cpu_rdata = alloc_buf[127:96];
                    endcase
                end else begin
                    wr_en    = 1'b1;
                    wr_index = index_r;
                    wr_tag   = r_tag;
                    wr_valid = 1'b1;
                    wr_dirty = 1'b1;
                    wr_data  = alloc_buf;
                    case (r_wordsel)
                        2'b00: wr_data[31:0]   = wdata_r;
                        2'b01: wr_data[63:32]  = wdata_r;
                        2'b10: wr_data[95:64]  = wdata_r;
                        2'b11: wr_data[127:96] = wdata_r;
                    endcase
                end
                next_state = IDLE;
            end

            default: next_state = IDLE;
        endcase
    end

endmodule



// Same behavioral memory model used for cache_fsm.v (direct-indexed, no modulo aliasing, latency-based Ready handshake)

module simple_memory #(
    parameter ADDR_WIDTH  = 32,
    parameter BLOCK_BITS  = 128,
    parameter INDEX_BITS  = 20,
    parameter LATENCY     = 3
)(
    input  wire                   clk,
    input  wire                   rst_n,
    input  wire                   mem_valid,
    input  wire                   mem_read_write,
    input  wire [ADDR_WIDTH-1:0]  mem_addr,
    input  wire [BLOCK_BITS-1:0]  mem_wdata,
    output reg  [BLOCK_BITS-1:0]  mem_rdata,
    output reg                    mem_ready
);
    reg [BLOCK_BITS-1:0] mem [0:(1<<INDEX_BITS)-1];
    reg [3:0] count;
    reg busy;

    wire [INDEX_BITS-1:0] blk_index = mem_addr[INDEX_BITS+3:4];

    integer k;
    initial begin
        for (k = 0; k < (1<<INDEX_BITS); k = k + 1)
            mem[k] = {BLOCK_BITS{1'b0}};
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            mem_ready <= 1'b0;
            mem_rdata <= {BLOCK_BITS{1'b0}};
            count     <= 0;
            busy      <= 1'b0;
        end else begin
            mem_ready <= 1'b0;
            if (mem_valid && !busy) begin
                busy  <= 1'b1;
                count <= 0;
            end else if (busy) begin
                if (count == LATENCY) begin
                    if (mem_read_write)
                        mem[blk_index] <= mem_wdata;
                    else
                        mem_rdata <= mem[blk_index];
                    mem_ready <= 1'b1;
                    busy      <= 1'b0;
                end else begin
                    count <= count + 1;
                end
            end
        end
    end
endmodule
