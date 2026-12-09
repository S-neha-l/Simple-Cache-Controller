module cache_fsm_controller #(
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
    input  wire                      cpu_valid,       // valid CPU request
    input  wire                      cpu_read_write,  // 0 = read, 1 = write
    input  wire [ADDR_WIDTH-1:0]     cpu_addr,
    input  wire [WORD_BITS-1:0]      cpu_wdata,
    output reg  [WORD_BITS-1:0]      cpu_rdata,
    output reg                      cpu_ready,       // cache op complete

    // Cache <-> Memory interface 
    output reg                      mem_valid,       // valid memory op
    output reg                      mem_read_write,  // 0 = read, 1 = write
    output reg  [ADDR_WIDTH-1:0]    mem_addr,
    output reg  [BLOCK_BITS-1:0]    mem_wdata,       // cache -> memory
    input  wire [BLOCK_BITS-1:0]    mem_rdata,       // memory -> cache
    input  wire                      mem_ready
);

  
    // Address decomposition
  
    wire [TAG_BITS-1:0]    addr_tag    = cpu_addr[ADDR_WIDTH-1 -: TAG_BITS];
    wire [INDEX_BITS-1:0]  addr_index  = cpu_addr[OFFSET_BITS +: INDEX_BITS];
    wire [OFFSET_BITS-1:0] addr_offset = cpu_addr[OFFSET_BITS-1:0];
    // which of the 4 words (32-bit) inside the 128-bit block
    wire [1:0]             word_sel    = addr_offset[3:2];

  
    // Cache storage arrays
  
    reg [BLOCK_BITS-1:0]  data_mem [0:NUM_BLOCKS-1];
    reg [TAG_BITS-1:0]    tag_mem  [0:NUM_BLOCKS-1];
    reg                   valid_mem[0:NUM_BLOCKS-1];
    reg                   dirty_mem[0:NUM_BLOCKS-1];

    integer i;

  
    // State register
    
    localparam IDLE        = 2'b00;
    localparam COMPARE_TAG = 2'b01;
    localparam WRITE_BACK  = 2'b10;
    localparam ALLOCATE    = 2'b11;

    reg [1:0] state, next_state;

    // Latch the request so it remains stable across multi-cycle miss handling
    reg [ADDR_WIDTH-1:0] addr_r;
    reg                  rw_r;
    reg [WORD_BITS-1:0]  wdata_r;

    wire [TAG_BITS-1:0]   r_tag    = addr_r[ADDR_WIDTH-1 -: TAG_BITS];
    wire [INDEX_BITS-1:0] r_index  = addr_r[OFFSET_BITS +: INDEX_BITS];
    wire [1:0]            r_wordsel= addr_r[3:2];

    wire hit = valid_mem[r_index] && (tag_mem[r_index] == r_tag);

    
    // Sequential: state register + request latch + cache array writes

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state <= IDLE;
            addr_r  <= {ADDR_WIDTH{1'b0}};
            rw_r    <= 1'b0;
            wdata_r <= {WORD_BITS{1'b0}};
            for (i = 0; i < NUM_BLOCKS; i = i + 1) begin
                valid_mem[i] <= 1'b0;
                dirty_mem[i] <= 1'b0;
                tag_mem[i]   <= {TAG_BITS{1'b0}};
                data_mem[i]  <= {BLOCK_BITS{1'b0}};
            end
        end else begin
            state <= next_state;

            // Latch the request when we leave Idle on a valid request
            if (state == IDLE && cpu_valid) begin
                addr_r  <= cpu_addr;
                rw_r    <= cpu_read_write;
                wdata_r <= cpu_wdata;
            end

            // Compare Tag state actions
          
            if (state == COMPARE_TAG && hit) begin
                // Hit: set valid, set tag (even though unchanged), and
                // on a write set dirty + update the selected word.
                valid_mem[r_index] <= 1'b1;
                tag_mem[r_index]   <= r_tag;
                if (rw_r) begin
                    dirty_mem[r_index] <= 1'b1;
                    case (r_wordsel)
                        2'b00: data_mem[r_index][31:0]    <= wdata_r;
                        2'b01: data_mem[r_index][63:32]   <= wdata_r;
                        2'b10: data_mem[r_index][95:64]   <= wdata_r;
                        2'b11: data_mem[r_index][127:96]  <= wdata_r;
                    endcase
                end
            end

            // Allocate completes: bring in new block from memory
          
            if (state == ALLOCATE && mem_ready) begin
                data_mem[r_index]  <= mem_rdata;
                tag_mem[r_index]   <= r_tag;
                valid_mem[r_index] <= 1'b1;
                dirty_mem[r_index] <= 1'b0; // Compare Tag
                                            // revisit will set dirty if
                                            // the original op was a write
            end
        end
    end

    
    // Next-state logic (combinational)
  
    always @(*) begin
        next_state = state;
        case (state)
            IDLE: begin
                if (cpu_valid)
                    next_state = COMPARE_TAG;
            end

            COMPARE_TAG: begin
                if (hit) begin
                    next_state = IDLE;        // Cache Hit / Mark Cache Ready
                end else if (!hit && valid_mem[r_index] && dirty_mem[r_index]) begin
                    next_state = WRITE_BACK; // Cache Miss, old block dirty
                end else begin
                    next_state = ALLOCATE;   // Cache Miss, old block clean
                end
            end

            WRITE_BACK: begin
                if (mem_ready)
                    next_state = ALLOCATE;             // Memory Ready
            end

            ALLOCATE: begin
                if (mem_ready)
                    next_state = COMPARE_TAG;          // Memory Ready
            end

            default: next_state = IDLE;
        endcase
    end

   
    // Moore outputs : depend only on current state (+ latched regs)

    always @(*) begin
        // Defaults (deasserted unless explicitly set, per the text)
        cpu_ready      = 1'b0;
        cpu_rdata      = {WORD_BITS{1'b0}};
        mem_valid      = 1'b0;
        mem_read_write = 1'b0;
        mem_addr       = {ADDR_WIDTH{1'b0}};
        mem_wdata      = {BLOCK_BITS{1'b0}};

        case (state)
            IDLE: begin
                // waiting for a valid CPU request; nothing asserted
            end

            COMPARE_TAG: begin
                if (hit) begin
                    cpu_ready = 1'b1;
                    if (!rw_r) begin
                        case (r_wordsel)
                            2'b00: cpu_rdata = data_mem[r_index][31:0];
                            2'b01: cpu_rdata = data_mem[r_index][63:32];
                            2'b10: cpu_rdata = data_mem[r_index][95:64];
                            2'b11: cpu_rdata = data_mem[r_index][127:96];
                        endcase
                    end
                end
                // on miss, no outputs asserted this cycle; FSM moves to
                // Write-Back or Allocate next cycle
            end

            WRITE_BACK: begin
                mem_valid      = 1'b1;
                mem_read_write = 1'b1; // write
                mem_addr       = {tag_mem[r_index], r_index, {OFFSET_BITS{1'b0}}};
                mem_wdata      = data_mem[r_index];
            end

            ALLOCATE: begin
                mem_valid      = 1'b1;
                mem_read_write = 1'b0; // read
                mem_addr       = {r_tag, r_index, {OFFSET_BITS{1'b0}}};
            end
        endcase
    end

endmodule



// Simple behavioral memory model: 128-bit wide, variable-latency Ready

module simple_memory #(
    parameter ADDR_WIDTH  = 32,
    parameter BLOCK_BITS  = 128,
    // Number of directly-addressable blocks, indexed WITHOUT modulo
    // (just a slice of the address). Must be a power of two large
    // enough to cover every byte address exercised by the testbench,
    // or distinct addresses will alias onto the same storage word.
    // 2^20 blocks * 16 bytes/block = 16 MiB of byte-address coverage,
    // comfortably covering addresses like 0x0, 0x8, 0x40000,...
    parameter INDEX_BITS  = 20,
    parameter LATENCY     = 3   // cycles before Ready asserts
)(
    input  wire                   clk,
    input  wire                   rst_n,
    input  wire                   mem_valid,
    input  wire                   mem_read_write, // 0=read,1=write
    input  wire [ADDR_WIDTH-1:0]  mem_addr,
    input  wire [BLOCK_BITS-1:0]  mem_wdata,
    output reg  [BLOCK_BITS-1:0]  mem_rdata,
    output reg                    mem_ready
);
    reg [BLOCK_BITS-1:0] mem [0:(1<<INDEX_BITS)-1];
    reg [3:0] count;
    reg busy;

    // Direct slice of the block-aligned address : not a modulo, so two
    // addresses only collide if they are identical within this window.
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
