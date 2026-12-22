`include "soc_addr_map.svh"  // 	定义 RAM 和各种 SoC 外设的地址
`include "dma_addr_map.svh"  // 	定义 DMA 相关寄存器和地址范围

// REAL/SOC-STRUCTURE
//
// simple_bus owns only address decode, peripheral request strobes, and the   simple_bus 负责三项功能。1. Address Decode（地址译码）判断当前 CPU 提供的地址属于哪个硬件模块。2. Peripheral Request Strobes（外设请求脉冲）Strobe 在数字电路里通常表示一个用于触发特定操作的控制信号。
// read-data mux. Peripheral state and transaction sequencing stay in the     ③ Read-data MUX（读取数据多路选择器）MUX 是 Multiplexer 的简写。在很多模块都拥有数据输出的情况下，选择其中一个模块的数据返回 CPU。
// selected endpoint. It represents the small SoC interconnect concept:
//   - low 128 KiB RAM
//   - high-address UART MMIO
//   - high-address timer MMIO
//   - board GPIO MMIO
//   - PHY MDIO MMIO
//   - TSE wrapper CPU-facing MMIO/CSR staging window
//
// Writes to unmapped addresses are ignored. Reads from unmapped addresses
// return zero. The optional warning below is simulation debug only.
module simple_bus(  // 这里开始是 定义模块的输入输出接口---CPU 侧的控制输入
    input clk,
    input rst_n,  // 低电平有效复位
    input mem_write,  // 这里的 mem_write 和 mem_read 已经经过上层 Mem_stage 的请求控制。这意味着只有在请求被正式接受时，CPU 才会真正向总线发出读写使能。这样可以避免 CPU 在等待响应期间重复执行同一个操作。
    input mem_read,
    input [31:0] addr,
    input [31:0] ram_dout,  // 来自各个硬件模块的数据输入. 输入输出方向是相对于当前模块而言
    input [31:0] uart_dout,
    input [31:0] timer_dout,
    input [31:0] board_dout,
    input [31:0] mdio_dout,
    input [31:0] tse_dout,
    input [31:0] dma_dout,
    output dma_mem_write, output dma_mem_read,  // 输出给各个外设的控制信号. 后面还有 Timer、GPIO、MDIO、TSE 等模块的对应信号。每个模块都具有一组独立的读写控制信号。总共七个模块，因此有14个读写控制输出。CPU 只需要提供两个读写控制信号，总线就能根据地址将它们分配给不同模块。
    output logic ram_mem_write,
    output logic ram_mem_read,
    output logic uart_mem_write,
    output logic uart_mem_read,
    output logic timer_mem_write,
    output logic timer_mem_read,
    output logic board_mem_write,
    output logic board_mem_read,
    output logic mdio_mem_write,
    output logic mdio_mem_read,
    output logic tse_mem_write,
    output logic tse_mem_read,
    output logic [31:0] dout  // 最终返回的数据
);

    localparam [31:0] DATA_RAM_START_ADDR = `SOC_DATA_RAM_START_ADDR;  // 这里开始是 定义各个模块的地址. 这里将头文件中的宏定义转换为当前模块内部使用的常量。
    localparam [31:0] DATA_RAM_END_ADDR   = `SOC_DATA_RAM_END_ADDR;
    localparam [31:0] UART_TX_DATA_ADDR   = `SOC_UART_TX_DATA_ADDR;
    localparam [31:0] UART_STATUS_ADDR    = `SOC_UART_STATUS_ADDR;
    localparam [31:0] UART_CTRL_ADDR      = `SOC_UART_CTRL_ADDR;
    localparam [31:0] UART_TX_LEVEL_ADDR  = `SOC_UART_TX_LEVEL_ADDR;
    localparam [31:0] TIMER_COUNTER_ADDR  = `SOC_TIMER_COUNTER_ADDR;
    localparam [31:0] TIMER_COMPARE_ADDR  = `SOC_TIMER_COMPARE_ADDR;
    localparam [31:0] TIMER_STATUS_ADDR   = `SOC_TIMER_STATUS_ADDR;
    localparam [31:0] MDIO_BASE_ADDR      = `SOC_MDIO_BASE_ADDR;
    localparam [31:0] MDIO_END_ADDR       = `SOC_MDIO_END_ADDR;
    localparam [31:0] BOARD_BASE_ADDR     = `SOC_BOARD_BASE_ADDR;
    localparam [31:0] BOARD_END_ADDR      = `SOC_BOARD_END_ADDR;
    localparam [31:0] TSE_BASE_ADDR       = `SOC_TSE_BASE_ADDR;
    localparam [31:0] TSE_END_ADDR        = `SOC_TSE_END_ADDR;

    wire ram_sel;  // 这里开始是 Address Decoder 地址译码器. 这里的 sel 是 Select 的缩写。每一个信号代表一个模块是否被当前地址选中。--- 定义选择信号
    wire uart_sel;
    wire timer_sel;
    wire board_sel;
    wire mdio_sel;
    wire tse_sel;
    wire mapped_sel;
    wire dma_sel = addr >= `DMA_BASE && addr < `DMA_END;  // DMA 地址译码. 当 CPU 提供的地址满足这一范围时即可访问DMA
    assign dma_mem_write = mem_write && dma_sel;  // 这里实现了 DMA 的读写使能控制。只有同时满足以下两个条件，才允许 DMA 执行写操作。- CPU 正在执行写操作。- CPU 提供的地址属于 DMA。
    assign dma_mem_read = mem_read && dma_sel;

    assign ram_sel = (addr >= DATA_RAM_START_ADDR) && (addr < DATA_RAM_END_ADDR);  // RAM 地址译码
    assign uart_sel = (addr == UART_TX_DATA_ADDR) ||  // UART 地址译码. 这里的 || 表示逻辑 OR。所以只要 CPU 提供的地址等于上述四个地址中的任意一个，就会选中 UART。硬件上可以理解为四个相等比较器连接一个 OR Gate。
                      (addr == UART_STATUS_ADDR) ||
                      (addr == UART_CTRL_ADDR) ||
                      (addr == UART_TX_LEVEL_ADDR);
    assign timer_sel = (addr == TIMER_COUNTER_ADDR) ||  // Timer 地址译码. 和 UART 一样，通过判断三个具体的寄存器地址来决定是否选中 Timer。
                       (addr == TIMER_COMPARE_ADDR) ||
                       (addr == TIMER_STATUS_ADDR);
    assign board_sel = (addr >= BOARD_BASE_ADDR) && (addr < BOARD_END_ADDR);  // GPIO、MDIO、TSE 地址译码. 这三个模块均采用地址范围译码。以 GPIO 为例：但是此时总线只知道要访问 GPIO，还不知道 GPIO 内部究竟应该读取 LED、SW 还是 KEY。这就是两级地址译码（Two-Level Address Decoding）
    assign mdio_sel = (addr >= MDIO_BASE_ADDR) && (addr < MDIO_END_ADDR);
    assign tse_sel = (addr >= TSE_BASE_ADDR) && (addr < TSE_END_ADDR);
    assign mapped_sel = ram_sel || uart_sel || timer_sel ||                   // mapped_sel. 这个信号主要用于文件最后的仿真调试。注意，mapped_sel = 1 只意味着地址被某个模块的译码逻辑接受，不一定代表该模块内部存在有效寄存器。
                        board_sel || mdio_sel || tse_sel || dma_sel;

    // Requests are combinational one-cycle qualifications of the CPU MEM-stage  读写使能控制逻辑
    // request. Defaults make the no-request/unmapped behavior explicit.
    always_comb begin  // always_comb 是 SystemVerilog 中用于描述组合逻辑的语法。
        ram_mem_write = 1'b0;
        ram_mem_read = 1'b0;
        uart_mem_write = 1'b0;
        uart_mem_read = 1'b0;
        timer_mem_write = 1'b0;
        timer_mem_read = 1'b0;
        board_mem_write = 1'b0;
        board_mem_read = 1'b0;
        mdio_mem_write = 1'b0;
        mdio_mem_read = 1'b0;
        tse_mem_write = 1'b0;
        tse_mem_read = 1'b0;

        if (mem_write) begin  // 写操作控制. 这段代码的意思是，当 CPU 发起写操作时，根据不同模块的选择信号决定谁获得写使能。 一个输入控制信号，根据选择条件被分配到不同输出。
            ram_mem_write = ram_sel;
            uart_mem_write = uart_sel;
            timer_mem_write = timer_sel;
            board_mem_write = board_sel;
            mdio_mem_write = mdio_sel;
            tse_mem_write = tse_sel;
        end
        if (mem_read) begin  // 读操作控制. 这一部分与写操作完全类似。
            ram_mem_read = ram_sel;
            uart_mem_read = uart_sel;
            timer_mem_read = timer_sel;
            board_mem_read = board_sel;
            mdio_mem_read = mdio_sel;
            tse_mem_read = tse_sel;
        end
    end

    // Address regions are non-overlapping; the priority order is nevertheless  Read Data Multiplexer 这里开始是 读取数据选择器. 这里实现的就是多路选择器。
    // explicit so an accidental future overlap has deterministic readback.  当前的地址空间没有重叠，但仍然明确规定读取数据的优先级。这套优先级只作用于返回数据的选择，并不能解决所有地址重叠问题。
    always_comb begin
        dout = 32'b0;
        if (ram_sel) begin
            dout = ram_dout;
        end else if (uart_sel) begin
            dout = uart_dout;
        end else if (timer_sel) begin
            dout = timer_dout;
        end else if (board_sel) begin
            dout = board_dout;
        end else if (mdio_sel) begin
            dout = mdio_dout;
        end else if (tse_sel) begin
            dout = tse_dout;
        end else if (dma_sel) begin
            dout = dma_dout;
        end
    end

`ifndef BOARD_DE2115  // 这里开始是 未映射地址的仿真警告
`ifndef SYNTHESIS  // 你可以把 Synthesis（综合）理解为将你写的 Verilog/SystemVerilog 代码转换成数字硬件电路的过程。
    always @(posedge clk or negedge rst_n) begin  // 需要同时满足三个条件才警告。1. 系统没有处于复位状态。2. CPU 正在执行写操作。3. 当前地址不属于任何已分配的模块。
        if (rst_n && mem_write && !mapped_sel) begin
            $display("WARNING: write to unmapped address 0x%08h ignored", addr);
        end
    end
`endif
`endif

endmodule
