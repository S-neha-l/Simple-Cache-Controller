# Simple Cache Controller

This is a Verilog implementation of the cache controller from Patterson &
Hennessy : a direct-mapped, write-back, write-allocate cache (16 KiB, 
1024 blocks, 4-word blocks, 32-bit addresses), controlled by a 4-state 
Moore FSM: Idle -> Compare Tag -> Write-Back / Allocate -> back to 
Compare Tag.

There are two versions in here:

- **behavioral/cache_fsm.v** : tag/valid/dirty/data arrays are read
  combinationally, so a hit or miss is known the same cycle the request
  comes in. This is basically the book's abstraction as-is, and it's
  the simpler one to read and simulate.
- **sram/sram_cache_fsm.v** : same FSM, but the storage is modelled as
  real synchronous single-port SRAMs (1-cycle read latency), which is
  closer to how this would actually get synthesised. Because of that
  extra latency it needs two more states (`TAG_LOOKUP` before compare,
  `FINISH` after an allocate) and takes a couple of extra cycles per
  access.

Both give identical results, just with different timing. I kept both
instead of picking one since the behavioral one is nice for
understanding the FSM, and the SRAM one is more honest about what it'd
actually cost in hardware.

## Running it

Each folder has the design + its testbench. Compile both files together:

\`\`\`
iverilog -Wall -g2012 -o a.out cache.v cache_tb.v
vvp a.out
\`\`\`

(swap in sram_cache.v sram_cache_tb.v for the SRAM version)

## What I tested

\`\`\`
READ  0x00000000  -> miss (compulsory), goes through Allocate
READ  0x00000004  -> hit
WRITE 0x00000008 <- 0xC0FFEE00   -> hit, sets dirty bit
READ  0x00000008  -> hit, reads back 0xC0FFEE00 correctly
READ  0x00040000  -> different tag, same index, old block dirty
                      -> Write-Back then Allocate
\`\`\`

Ran this against both versions and got the same output from each —
confirms the SRAM version isn't just faster/slower but actually
behaves the same way.
