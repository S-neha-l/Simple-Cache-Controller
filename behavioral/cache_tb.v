module tb_cache_fsm;

    reg clk, rst_n;
    reg cpu_valid, cpu_read_write;
    reg [31:0] cpu_addr;
    reg [31:0] cpu_wdata;
    wire [31:0] cpu_rdata;
    wire cpu_ready;

    wire mem_valid, mem_read_write;
    wire [31:0] mem_addr;
    wire [127:0] mem_wdata, mem_rdata;
    wire mem_ready;

    cache_fsm_controller dut (
        .clk(clk), .rst_n(rst_n),
        .cpu_valid(cpu_valid), .cpu_read_write(cpu_read_write),
        .cpu_addr(cpu_addr), .cpu_wdata(cpu_wdata),
        .cpu_rdata(cpu_rdata), .cpu_ready(cpu_ready),
        .mem_valid(mem_valid), .mem_read_write(mem_read_write),
        .mem_addr(mem_addr), .mem_wdata(mem_wdata),
        .mem_rdata(mem_rdata), .mem_ready(mem_ready)
    );

    simple_memory mem (
        .clk(clk), .rst_n(rst_n),
        .mem_valid(mem_valid), .mem_read_write(mem_read_write),
        .mem_addr(mem_addr), .mem_wdata(mem_wdata),
        .mem_rdata(mem_rdata), .mem_ready(mem_ready)
    );

    // 10 ns clock
    always #5 clk = ~clk;

    task do_request(input rw, input [31:0] addr, input [31:0] wdata);
        begin
            @(negedge clk);
            cpu_valid      = 1'b1;
            cpu_read_write = rw;
            cpu_addr       = addr;
            cpu_wdata      = wdata;
            @(negedge clk);
            cpu_valid = 1'b0;
            wait (cpu_ready == 1'b1);
            if (!rw)
                $display("[%0t] READ  addr=%h -> data=%h", $time, addr, cpu_rdata);
            else
                $display("[%0t] WRITE addr=%h <- data=%h", $time, addr, wdata);
            @(negedge clk);
        end
    endtask

    initial begin
        clk = 0;
        rst_n = 0;
        cpu_valid = 0; cpu_read_write = 0; cpu_addr = 0; cpu_wdata = 0;
        repeat (3) @(negedge clk);
        rst_n = 1;

        // 1) Read a clean line -> compulsory miss, Allocate only
        do_request(1'b0, 32'h0000_0000, 32'h0000_0000);

        // 2) Read same line again -> hit
        do_request(1'b0, 32'h0000_0004, 32'h0000_0000);

        // 3) Write to same line -> hit, sets dirty
        do_request(1'b1, 32'h0000_0008, 32'hC0FF_EE00);

        // 4) Read back the word just written -> hit
        do_request(1'b0, 32'h0000_0008, 32'h0000_0000);

        // 5) Access a different address with the SAME index but
        //    different tag -> miss on a DIRTY block -> Write-Back then Allocate
        do_request(1'b0, 32'h0004_0000, 32'h0000_0000);

        $display("All transactions complete.");
        $finish;
    end

    initial begin
        $dumpfile("cache_fsm.vcd");
        $dumpvars(0, tb_cache_fsm);
    end

endmodule
