`include "soc_addr_map.svh"  // 定义 RAM 和各个外设的地址
`include "v40_clock_config.svh" // 定义系统时钟、UART 波特率等配置参数

// REAL/SOC-STRUCTURE COMPATIBILITY WRAPPER
//
// data_mem is the integration point seen by Mem_stage. It instantiates RAM,      从 CPU 的 Mem_stage 看过去，data_mem 是整个数据存储和外设系统的集成入口。
// UART, timer, GPIO, MDIO, and the CPU-facing TSE wrapper; simple_bus alone owns 
// address decode and read-data selection. In BOARD_DE2115 builds it also joins   意思是，真正负责地址译码和读取数据选择的是 simple_bus。
// the TSE CSR/stream boundary to tse_mii_board_if. It does not implement packet  意思是，data_mem 本身不负责数据包缓存，也不直接驱动 MII 数据接口。这些具体功能交给它所连接的其他模块完成。
// buffering or drive MII data itself.
module data_mem( // 这里开始是 定义 CPU 侧的接口。这一部分定义了 CPU 和 data_mem 之间的通信接口。
    input clk,
    input rst_n,
    input mem_write,
    input mem_read,
    input req_start,  // 	CPU 发起访问请求
    input [2:0] mem_funct3, //	指定访存数据类型. 这个信号来自 RISC-V 指令中的 funct3 字段。
    input [31:0] addr, //	需要访问的地址
    input [31:0] din, //	CPU 要写入的数据
    output logic [31:0] dout, // 返回给 CPU 的数据
    output logic req_ready, // 可以接受请求
    output logic rsp_valid, // 当前响应有效
    output logic rsp_error // 访问错误指示
`ifdef BOARD_DE2115   // 这里开始是 开发板接口与仿真接口
    ,
    input [17:0] board_sw,
    input [3:0] board_key,
    output [17:0] board_ledr,
    output [8:0] board_ledg,
    output uart_txd,
    output enet0_rst_n,
    output enet0_mdc,
    input enet0_mdio_in,
    output enet0_mdio_drive_low,
    input enet0_tx_clk,
    output [3:0] enet0_tx_data,
    output enet0_tx_en,
    output enet0_tx_er,
    input enet0_rx_clk,
    input [3:0] enet0_rx_data,
    input enet0_rx_dv,
    input enet0_rx_er,
    input enet0_rx_crs,
    input enet0_rx_col,
    input enet0_link100
`endif
`ifdef TSE_NET_SIM  // 表示用于以太网网络仿真的接口。这些信号允许我们在没有真实开发板和网线的情况下，通过仿真程序向系统输入模拟网络数据。
    ,
    input [31:0] sim_tse_rx_data,
    input [1:0] sim_tse_rx_empty,
    input sim_tse_rx_valid,
    input sim_tse_rx_startofpacket,
    input sim_tse_rx_endofpacket,
    output sim_tse_rx_ready,
    output [31:0] sim_tse_tx_data,
    output [1:0] sim_tse_tx_empty,
    output sim_tse_tx_valid,
    output sim_tse_tx_startofpacket,
    output sim_tse_tx_endofpacket,
    input sim_tse_tx_ready
`endif
);

    logic [31:0] bus_dout; // 这里开始是 CPU 访问请求与响应机制---判断 CPU 正在访问什么---表示总线当前选择出来的读取数据。因为整个系统里有很多模块都可以返回数据，需要通过一个 Multiplexer（多路选择器）选出正确的数据。
    logic ram_response_pending;  // 这个信号用于记录已经发起了 RAM 读取操作，但数据还需要等待
    wire request_is_ram = (addr >= `SOC_DATA_RAM_START_ADDR) &&  // 判断当前访问的地址是否属于 RAM。RAM在这个项目的容量为128KiB，32768x32bits
                          (addr < `SOC_DATA_RAM_END_ADDR);
    wire request_accept = req_start && req_ready; // 表示双方同时满足条件时，请求才能正式被接受。这就是前面提到的握手机制 handshake。

`ifdef V40_RANDOM_DMEM_WAIT // 70-109模拟 RAM 随机延迟.这一部分是仿真测试使用的代码, 它的目的是人为制造随机的存储器等待时间，测试 CPU 能否正确处理数据没有及时返回的情况。
    integer sim_wait_max; // 	最大随机等待周期数
    logic [7:0] sim_wait_count;  // 当前剩余等待周期
    logic sim_wait_active; // 	是否正在等待
    logic [15:0] sim_wait_lfsr; // 产生伪随机数

    initial begin
        sim_wait_max = 3;
        if (!$value$plusargs("DMEM_WAIT_MAX=%d", sim_wait_max))
            sim_wait_max = 3;
    end

    assign req_ready = sim_wait_active && (sim_wait_count == 0); // 直到满足这一行才允许接受请求。这种让发送方暂时等待的机制叫作 Backpressure（背压）。

    // Simulation-only ready backpressure. The request address/control remain
    // stable in Mem_stage until request_accept. This logic is not present in
    // either Quartus board revision.
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            sim_wait_count <= 8'b0;
            sim_wait_active <= 1'b0;
            sim_wait_lfsr <= 16'h1ACE;
        end else begin
            sim_wait_lfsr <= {sim_wait_lfsr[14:0], // Linear Feedback Shift Register（线性反馈移位寄存器）, 使用移位寄存器和 XOR 门生成伪随机序列
                              sim_wait_lfsr[15] ^ sim_wait_lfsr[13] ^
                              sim_wait_lfsr[12] ^ sim_wait_lfsr[10]};
            if (!sim_wait_active && req_start) begin
                sim_wait_active <= 1'b1;
                sim_wait_count <= sim_wait_lfsr[7:0] % (sim_wait_max + 1); // 默认 sim_wait_max 为 3，因此随机计数值可以为 0、1、2、3。
            end else if (sim_wait_active && (sim_wait_count != 0)) begin
                sim_wait_count <= sim_wait_count - 8'd1; // 每个时钟周期减 1。
            end else if (request_accept) begin
                sim_wait_active <= 1'b0;
            end
        end
    end
`else
    assign req_ready = 1'b1;  // 实际 FPGA 中, 正常开发板版本中，请求接口始终准备好接受请求。
`endif
    assign rsp_error = 1'b0; // 同时，这个模块将错误响应固定为 0，意味着它没有通过 rsp_error 向 CPU 报告访问错误。注意，能够立即接受请求并不意味着能够立即返回读取数据。

    // MMIO data is sampled on the request edge, so side-effecting reads are // RAM 和 MMIO 的响应时序（第 111–135 行）
    // asserted exactly once. The synchronous M9K response is sampled one edge Side Effect 指的是副作用。有些外设寄存器被读取时，其内部状态可能发生变化。如果 CPU 需要等待响应，却因为等待重复发起了读取，就可能意外取走两个数据。
    // later. Both cases then use the same explicit rsp_valid contract.
    always @(posedge clk or negedge rst_n) begin  // 这部分是异步复位逻辑。当复位时：- 清空响应有效信号。- 清空返回数据。- 清除 RAM 等待状态。
        if (!rst_n) begin
            rsp_valid <= 1'b0;
            dout <= 32'b0;
            ram_response_pending <= 1'b0;
        end else begin
            rsp_valid <= 1'b0;
            if (ram_response_pending) begin  // 如果之前已经发起了一次 RAM 读取，那么现在将 RAM 返回的数据交给 CPU，并通知 CPU 数据有效。
                dout <= bus_dout;
                rsp_valid <= 1'b1;
                ram_response_pending <= 1'b0;
            end
            if (request_accept) begin  // 情况一：读取 RAM, 等下一个时钟上升沿再取得数据。. 情况二：读取 MMIO 或执行写操作, 在接受请求的时钟上升沿就更新响应。
                if (mem_read && request_is_ram) begin
                    ram_response_pending <= 1'b1;
                end else begin
                    dout <= mem_read ? bus_dout : 32'b0;
                    rsp_valid <= 1'b1;
                end
            end
        end
    end

    // One qualified read/write pair per simple_bus endpoint. 这里开始是 定义总线与 DMA 的内部信号（第 137–168 行）尽管 CPU 只提供一组 mem_write 和 mem_read，但是每一个外设都需要自己的读写控制信号。因此需要通过总线进行分配。
    wire ram_mem_write;
    wire ram_mem_read;
    wire uart_mem_write;
    wire uart_mem_read;
    wire timer_mem_write;
    wire timer_mem_read;
    wire board_mem_write;
    wire board_mem_read;
    wire mdio_mem_write;
    wire mdio_mem_read;
    wire tse_mem_write;
    wire tse_mem_read;
    wire dma_mem_write, dma_mem_read;  // 这里开始是 Packet DMA 模块（第 150–194 行）
    wire [31:0] dma_dout;
    wire dma_enabled, dma_busy, dma_dmem_access_active;
    wire dma_packet_lock, dma_direction, dma_commit, dma_cancel;
    wire dma_rx_pop, dma_tx_autorun;
    wire dma_descriptor_lock_valid, dma_payload_lock_valid;
    wire [31:0] dma_descriptor_lock_addr, dma_descriptor_lock_length;
    wire [31:0] dma_payload_lock_addr, dma_payload_lock_length;
    wire [31:0] dma_length;
    wire dma_dm_req, dma_dm_write, dma_dm_ready, dma_dm_rvalid;
    wire [31:0] dma_dm_addr, dma_dm_wdata, dma_dm_rdata;
    wire [3:0] dma_byteena;
    wire [3:0] dma_packet_byteena;
    wire dma_pkt_req, dma_pkt_write, dma_pkt_ready, dma_pkt_rvalid;
    wire [10:0] dma_pkt_addr;
    wire [31:0] dma_pkt_wdata, dma_pkt_rdata;
    wire dma_rx_available, dma_tx_available;
    wire dma_descriptor_conflict, dma_payload_conflict, dma_pkt_conflict;
    wire [15:0] dma_rx_length;

    packet_dma u_packet_dma (
        .clk(clk), .rst_n(rst_n),
        .mem_write(dma_mem_write), .mem_read(dma_mem_read), .addr(addr), .din(din), .dout(dma_dout),
        .rx_available(dma_rx_available), .rx_length(dma_rx_length), .tx_available(dma_tx_available),
        .descriptor_conflict(dma_descriptor_conflict),  // Descriptor（描述符）是一份用来描述 DMA 搬运任务的数据结构。---	描述符区域访问冲突
        .payload_conflict(dma_payload_conflict),  // Payload（有效载荷）是 DMA 真正需要搬运的数据内容。---有效数据区域访问冲突
        .packet_conflict(dma_pkt_conflict), // 数据包缓冲区访问冲突
        .enabled(dma_enabled), .busy(dma_busy), // DMA 的控制信号,
        .dmem_access_active(dma_dmem_access_active), // 这些信号用于协调 DMA、RAM 和以太网缓冲区之间的工作。
        .descriptor_lock_valid(dma_descriptor_lock_valid),  // Lock 对相关内存区域进行保护，并检测访问冲突
        .descriptor_lock_addr(dma_descriptor_lock_addr),
        .descriptor_lock_length(dma_descriptor_lock_length),
        .payload_lock_valid(dma_payload_lock_valid),
        .payload_lock_addr(dma_payload_lock_addr),
        .payload_lock_length(dma_payload_lock_length),
        .packet_lock(dma_packet_lock), .direction(dma_direction),
        .length(dma_length), .commit(dma_commit), .cancel(dma_cancel),
        .rx_pop(dma_rx_pop), .tx_autorun(dma_tx_autorun),
        .dm_req(dma_dm_req), .dm_write(dma_dm_write), .dm_addr(dma_dm_addr),  // 连接 Data RAM, 其中 dm 表示 Data Memory。
        .dm_wdata(dma_dm_wdata), .dm_byteena(dma_byteena),
        .dm_ready(dma_dm_ready), .dm_rvalid(dma_dm_rvalid), .dm_rdata(dma_dm_rdata),
        .pkt_req(dma_pkt_req), .pkt_write(dma_pkt_write), .pkt_addr(dma_pkt_addr), .pkt_wdata(dma_pkt_wdata),  // 连接 Packet Buffer
        .pkt_byteena(dma_packet_byteena),
        .pkt_ready(dma_pkt_ready), .pkt_rvalid(dma_pkt_rvalid), .pkt_rdata(dma_pkt_rdata)
    );

    // Endpoint read data returned through the simple_bus mux. 这里开始是 各个模块的返回数据与 TSE 接口
    wire [31:0] ram_dout; // 各个外设返回的数据, 每个模块都有自己的 32 bit 数据输出。
    wire [31:0] uart_dout;
    wire [31:0] timer_dout;
    wire [31:0] board_dout;
    wire [31:0] mdio_dout;
    wire [31:0] tse_dout;

    // Generated-TSE CSR command/response channel.  TSE CSR 接口 CSR 全称为 Control and Status Register（控制与状态寄存器）。这里指的是以太网 TSE MAC IP 的控制和状态寄存器，与 RISC-V 指令集内部的 CSR 要区分开, CPU 可以通过这些寄存器配置或者查询 MAC 的运行状态。
    wire [9:0] tse_csr_address;
    wire tse_csr_read;
    wire tse_csr_write;
    wire [31:0] tse_csr_writedata;
    logic [31:0] tse_csr_readdata;
    wire tse_csr_waitrequest;
    logic tse_csr_readdatavalid;
`ifndef BOARD_DE2115
    // Non-board firmware simulation models the two alignment CSRs that v24
    // programs. Their reset values match ENABLE_SHIFT16=1 in the generated IP.
    logic [31:0] sim_tse_tx_cmd_stat;
    logic [31:0] sim_tse_rx_cmd_stat;
`endif

    // Avalon-ST packet channels between the MMIO packet buffer and MAC side.  Avalon-ST 数据流接口, 这里涉及 Intel FPGA 中常见的一种接口。它主要用于不同硬件模块之间连续传输数据。
    wire [31:0] tse_tx_data;
    wire [1:0] tse_tx_empty;
    wire tse_tx_valid;
    wire tse_tx_startofpacket;
    wire tse_tx_endofpacket;
    wire tse_tx_ready;
    wire [31:0] tse_rx_data;
    wire [1:0] tse_rx_empty;
    wire tse_rx_valid;
    wire tse_rx_startofpacket;
    wire tse_rx_endofpacket;
    wire tse_rx_ready;
    wire mii_debug_mem_write;
    wire mii_debug_mem_read;
    wire [31:0] mii_debug_rdata;
    wire [3:0] tse_phy_txd;
    wire tse_phy_tx_en;
    wire tse_phy_tx_er;
    wire tse_phy_mdc;
    wire tse_phy_mdio_out;
    wire tse_phy_mdio_oe;
    wire tse_phy_reset_n;
    wire tse_eth_mode;
    wire tse_ena_10;

    wire uart_txd_i;
    wire [17:0] board_ledr_i;
    wire [8:0] board_ledg_i;
    wire phy_reset_n_i;
    wire mdio_mdc_i;
    wire mdio_drive_low_i;

`ifdef BOARD_DE2115  // 这里开始是 开发板与仿真环境的配置
    localparam integer BOARD_CLK_HZ = `V40_SOC_CLK_HZ;  // localparam 用于在模块内部定义常量。localparam 不能通过普通的模块实例化参数覆盖。
    localparam integer PHY_RESET_CYCLES = `V40_PHY_RESET_CYCLES;
    localparam integer SOC_CLK_HZ = BOARD_CLK_HZ;
    wire [17:0] board_sw_i = board_sw;
    wire [3:0] board_key_i = board_key;
    wire mdio_in_i = enet0_mdio_in;

    assign board_ledr = board_ledr_i;
    assign board_ledg = board_ledg_i;
    assign uart_txd = uart_txd_i;
    assign enet0_rst_n = phy_reset_n_i;
    assign enet0_mdc = mdio_mdc_i;
    assign enet0_mdio_drive_low = mdio_drive_low_i;

    localparam integer PHY_SIM_MODEL = 0;
`else
    localparam integer SOC_CLK_HZ = `V40_SOC_CLK_HZ;
    wire [17:0] board_sw_i = 18'b0;
    wire [3:0] board_key_i = 4'hf;
    wire mdio_in_i = 1'b1;

    localparam integer PHY_SIM_MODEL = 1;
    localparam integer PHY_RESET_CYCLES = 100;
`endif

    // CPU MEM-stage request decode and readback mux.  这里开始是 Simple Bus 总线模块, 这一部分实例化了 SoC 文件夹中的第三个文件 simple_bus.sv。
    simple_bus u_simple_bus ( // 它主要负责两件事情。1. Address Decode（地址译码）根据 CPU 提供的地址，决定哪个硬件模块应该工作。2. Read Data Selection（读取数据选择）根据 CPU 提供的地址，决定将哪个模块的数据返回给 CPU。
        .dma_dout(dma_dout), .dma_mem_write(dma_mem_write), .dma_mem_read(dma_mem_read), //  simple_bus 接收了 addr、mem_write 和 mem_read，但没有接收 CPU 写入的数据 din。这是因为学长直接将 din 连接到了各个外设，由总线决定哪个模块获得写入使能。
        .clk(clk), // 也就是说，多个模块可以同时看到写入的数据，但只有被选中的模块才真正执行写入。
        .rst_n(rst_n),
        .mem_write(mem_write),
        .mem_read(mem_read),
        .addr(addr),
        .ram_dout(ram_dout),
        .uart_dout(uart_dout),
        .timer_dout(timer_dout),
        .board_dout(board_dout),
        .mdio_dout(mdio_dout),
        .tse_dout(tse_dout),
        .ram_mem_write(ram_mem_write),
        .ram_mem_read(ram_mem_read),
        .uart_mem_write(uart_mem_write),
        .uart_mem_read(uart_mem_read),
        .timer_mem_write(timer_mem_write),
        .timer_mem_read(timer_mem_read),
        .board_mem_write(board_mem_write),
        .board_mem_read(board_mem_read),
        .mdio_mem_write(mdio_mem_write),
        .mdio_mem_read(mdio_mem_read),
        .tse_mem_write(tse_mem_write),
        .tse_mem_read(tse_mem_read),
        .dout(bus_dout)
    );

    data_ram #(.DMA_ENABLE(1)) u_data_ram ( // 这里开始是 Data RAM 模块.这里才真正实例化了数据存储器。---这里表示在这个 RAM 模块中启用 DMA 相关功能。 CPU 和 DMA 在这里都有访问 RAM 的硬件接口。
        .dma_access_active(dma_dmem_access_active),
        .descriptor_lock_valid(dma_descriptor_lock_valid),
        .descriptor_lock_addr(dma_descriptor_lock_addr),
        .descriptor_lock_length(dma_descriptor_lock_length),
        .payload_lock_valid(dma_payload_lock_valid),
        .payload_lock_addr(dma_payload_lock_addr),
        .payload_lock_length(dma_payload_lock_length),
        .dma_req(dma_dm_req), .dma_write(dma_dm_write), .dma_addr(dma_dm_addr),
        .dma_wdata(dma_dm_wdata), .dma_byteena(dma_byteena),
        .dma_ready(dma_dm_ready), .dma_rvalid(dma_dm_rvalid), .dma_rdata(dma_dm_rdata),
        .descriptor_conflict(dma_descriptor_conflict),
        .payload_conflict(dma_payload_conflict),
        .clk(clk),
        .rst_n(rst_n),
        .mem_write(ram_mem_write),
        .mem_read(ram_mem_read),
        .mem_funct3(mem_funct3),
        .addr(addr),
        .din(din),
        .dout(ram_dout)
    );

    uart_mmio #(  // 这里开始是 各个外围 IP 的实例化--- UART MMIO。CPU 通过向 UART 对应的 MMIO 地址写入数据，实现串口发送。例如，可以向 0x10000000 写入字符 A 的 ASCII 码 65，供 UART 发送。
        .CLK_HZ(SOC_CLK_HZ),
        .BAUD(`V40_UART_BAUD)
    ) u_uart_mmio (
        .clk(clk),
        .rst_n(rst_n),
        .mem_write(uart_mem_write),
        .mem_read(uart_mem_read),
        .addr(addr),
        .din(din),
        .dout(uart_dout),
        .uart_txd(uart_txd_i)
    );

    timer_mmio u_timer_mmio ( // Timer MMIO 定时器 它可以用于：- 计算程序运行时间。- 实现延迟。- 网络协议超时管理。- 测量硬件加速前后的性能。
        .clk(clk),
        .rst_n(rst_n),
        .mem_write(timer_mem_write),
        .mem_read(timer_mem_read),
        .addr(addr),
        .din(din),
        .dout(timer_dout)
    );

    board_gpio_mmio u_board_gpio_mmio ( // Board GPIO MMIO GPIO 全称为 General Purpose Input/Output（通用输入输出）。负责管理：- 18 个拨码开关。- 4 个按键。- 18 个红色 LED。- 9 个绿色 LED。现在我们可以把这个文件与之前的 board_top_de2115.sv 完整地连接起来了。
        .clk(clk),
        .rst_n(rst_n),
        .mem_write(board_mem_write),
        .mem_read(board_mem_read),
        .addr(addr),
        .din(din),
        .sw_in(board_sw_i),
        .key_in(board_key_i),
        .ledr_out(board_ledr_i),
        .ledg_out(board_ledg_i),
        .dout(board_dout)
    );

    phy_mdio_mmio #( // PHY MDIO MMIO 这里负责通过 MDIO 管理以太网 PHY 芯片。通过这个 MMIO 模块，CPU 就可以访问 PHY 的管理功能。例如，配置 PHY、读取链路状态以及控制 PHY 复位等。
        .CLK_HZ(SOC_CLK_HZ),
        .MDC_HZ(`V40_MDIO_MDC_HZ),
        .HW_RESET_CYCLES(PHY_RESET_CYCLES),
        .SIM_PHY_MODEL(PHY_SIM_MODEL)
    ) u_phy_mdio_mmio (
        .clk(clk),
        .rst_n(rst_n),
        .mem_write(mdio_mem_write),
        .mem_read(mdio_mem_read),
        .addr(addr),
        .din(din),
        .mdio_in(mdio_in_i),
        .dout(mdio_dout),
        .phy_reset_n(phy_reset_n_i),
        .mdc(mdio_mdc_i),
        .mdio_drive_low(mdio_drive_low_i)
    );

`ifdef BOARD_DE2115  // 这里开始是 连接 Intel TSE MAC---真实开发板模式
    // The only custom-RTL boundary to the generated Intel TSE and ENET0 MII.  这里实例化了 tse_mii_board_if 模块。这个模块是学长自己编写的 RTL 与 Intel 生成的 TSE IP、开发板 MII 接口之间的连接边界。
    tse_mii_board_if u_tse_mii_board_if (
        .clk(clk),
        .rst_n(rst_n),
        .csr_address(tse_csr_address),
        .csr_read(tse_csr_read),
        .csr_write(tse_csr_write),
        .csr_writedata(tse_csr_writedata),
        .csr_readdata(tse_csr_readdata),
        .csr_waitrequest(tse_csr_waitrequest),
        .csr_readdatavalid(tse_csr_readdatavalid),
        .tx_data(tse_tx_data),
        .tx_empty(tse_tx_empty),
        .tx_valid(tse_tx_valid),
        .tx_startofpacket(tse_tx_startofpacket),
        .tx_endofpacket(tse_tx_endofpacket),
        .tx_ready(tse_tx_ready),
        .rx_data(tse_rx_data),
        .rx_empty(tse_rx_empty),
        .rx_valid(tse_rx_valid),
        .rx_startofpacket(tse_rx_startofpacket),
        .rx_endofpacket(tse_rx_endofpacket),
        .rx_ready(tse_rx_ready),
        .mii_debug_mem_write(mii_debug_mem_write),
        .mii_debug_mem_read(mii_debug_mem_read),
        .mii_debug_addr(addr),
        .mii_debug_wdata(din),
        .mii_debug_rdata(mii_debug_rdata),
        .phy_reset_n(phy_reset_n_i),
        .enet0_tx_clk(enet0_tx_clk),
        .enet0_rx_clk(enet0_rx_clk),
        .enet0_rx_data(enet0_rx_data),
        .enet0_rx_dv(enet0_rx_dv),
        .enet0_rx_er(enet0_rx_er),
        .enet0_rx_crs(enet0_rx_crs),
        .enet0_rx_col(enet0_rx_col),
        .enet0_link100(enet0_link100),
        .enet0_tx_data(enet0_tx_data),
        .enet0_tx_en(enet0_tx_en),
        .enet0_tx_er(enet0_tx_er),
        .eth_mode(tse_eth_mode),
        .ena_10(tse_ena_10)
    );
`else // 仿真模式.如果当前没有定义开发板模式，代码就会使用简化的 MAC 寄存器仿真逻辑。
    assign tse_csr_waitrequest = 1'b0;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            tse_csr_readdata <= 32'b0;
            tse_csr_readdatavalid <= 1'b0;
            sim_tse_tx_cmd_stat <= 32'h00040000;
            sim_tse_rx_cmd_stat <= 32'h02000000;
        end else begin
            tse_csr_readdatavalid <= tse_csr_read;
            if (tse_csr_write) begin
                case (tse_csr_address)
                    10'h03a: sim_tse_tx_cmd_stat <= tse_csr_writedata; //这里主要模拟了两个与收发数据对齐有关的 MAC 寄存器。
                    10'h03b: sim_tse_rx_cmd_stat <= tse_csr_writedata; //
                    default: begin
                    end
                endcase
            end
            if (tse_csr_read) begin
                case (tse_csr_address)
                    10'h03a: tse_csr_readdata <= sim_tse_tx_cmd_stat;
                    10'h03b: tse_csr_readdata <= sim_tse_rx_cmd_stat;
                    default: tse_csr_readdata <= {16'h5453, 6'b0,
                                                  tse_csr_address};
                endcase
            end
        end
    end

    // Non-board simulation keeps the synthetic stream boundary so CPU/MMIO
    // tests do not need the encrypted generated TSE simulation model.
`ifdef TSE_NET_SIM  // 如果启用了网络仿真，就连接仿真环境提供的收发数据流。
    assign tse_tx_ready = sim_tse_tx_ready;
    assign tse_rx_data = sim_tse_rx_data;
    assign tse_rx_empty = sim_tse_rx_empty;
    assign tse_rx_valid = sim_tse_rx_valid;
    assign tse_rx_startofpacket = sim_tse_rx_startofpacket;
    assign tse_rx_endofpacket = sim_tse_rx_endofpacket;
    assign sim_tse_rx_ready = tse_rx_ready;
    assign sim_tse_tx_data = tse_tx_data;
    assign sim_tse_tx_empty = tse_tx_empty;
    assign sim_tse_tx_valid = tse_tx_valid;
    assign sim_tse_tx_startofpacket = tse_tx_startofpacket;
    assign sim_tse_tx_endofpacket = tse_tx_endofpacket;
`else  // 否则。模拟发送端始终可以接受数据，接收端没有有效网络数据。这样就能够在不运行完整 Intel TSE IP 仿真模型的情况下，验证 CPU 和 MMIO 等功能。
    assign tse_tx_ready = 1'b1;
    assign tse_rx_data = 32'b0;
    assign tse_rx_empty = 2'b0;
    assign tse_rx_valid = 1'b0;
    assign tse_rx_startofpacket = 1'b0;
    assign tse_rx_endofpacket = 1'b0;
`endif
    assign tse_eth_mode = 1'b0;
    assign tse_ena_10 = 1'b0;
    // TSE_NET_SIM is intentionally not an MII-side generated-IP
    // execution path.  A zero status makes firmware report this as unavailable
    // instead of inferring physical-wire activity from FF-side counters.
    assign mii_debug_rdata = 32'b0;
`endif

    // CPU-facing TSE MMIO control registers and packet-stream window.  这里开始是 TSE MAC Wrapper.这是整个文件最后一个重要模块。它主要负责将三个部分连接起来。1. CPU 的 MMIO 访问接口。2. Packet DMA 的数据访问接口。3. Intel TSE MAC 的控制与数据流接口。
    tse_mac_wrapper #(.DMA_ENABLE(1)) u_tse_mac_wrapper (
        .dma_lock(dma_packet_lock), .dma_direction(dma_direction), // DMA 接口. 负责 DMA 和网络数据包缓冲区之间的操作协调。
        .dma_commit(dma_commit), .dma_cancel(dma_cancel),
        .dma_rx_pop(dma_rx_pop), .dma_tx_autorun(dma_tx_autorun),
        .dma_mode_active(dma_enabled), .dma_length(dma_length),
        .dma_req(dma_pkt_req), .dma_write(dma_pkt_write), .dma_addr(dma_pkt_addr),
        .dma_wdata(dma_pkt_wdata), .dma_byteena(dma_packet_byteena),
        .dma_ready(dma_pkt_ready), .dma_rvalid(dma_pkt_rvalid), .dma_rdata(dma_pkt_rdata),
        .dma_rx_available(dma_rx_available), .dma_rx_length(dma_rx_length),
        .dma_tx_available(dma_tx_available), .dma_conflict(dma_pkt_conflict),
        .clk(clk),
        .rst_n(rst_n),
        .cpu_mem_write(tse_mem_write),  // CPU 接口. 允许 CPU 通过 MMIO 访问 TSE 相关控制寄存器和数据窗口。
        .cpu_mem_read(tse_mem_read),
        .cpu_addr(addr),
        .cpu_wdata(din),
        .cpu_rdata(tse_dout),
        .tse_csr_address(tse_csr_address), // MAC 控制接口. 负责与 Intel MAC IP 的配置寄存器进行通信。
        .tse_csr_read(tse_csr_read),
        .tse_csr_write(tse_csr_write),
        .tse_csr_writedata(tse_csr_writedata),
        .tse_csr_readdata(tse_csr_readdata),
        .tse_csr_waitrequest(tse_csr_waitrequest),
        .tse_csr_readdatavalid(tse_csr_readdatavalid),
        .tse_tx_data(tse_tx_data), // 网络数据流接口. 负责真正的网络数据流传输。
        .tse_tx_empty(tse_tx_empty),
        .tse_tx_valid(tse_tx_valid),
        .tse_tx_startofpacket(tse_tx_startofpacket),
        .tse_tx_endofpacket(tse_tx_endofpacket),
        .tse_tx_ready(tse_tx_ready),
        .tse_rx_data(tse_rx_data),
        .tse_rx_empty(tse_rx_empty),
        .tse_rx_valid(tse_rx_valid),
        .tse_rx_startofpacket(tse_rx_startofpacket),
        .tse_rx_endofpacket(tse_rx_endofpacket),
        .tse_rx_ready(tse_rx_ready),
        .mii_debug_mem_write(mii_debug_mem_write),
        .mii_debug_mem_read(mii_debug_mem_read),
        .mii_debug_rdata(mii_debug_rdata),
        .phy_tx_clk(clk),
        .phy_rx_clk(clk),
        .phy_rxd(4'b0),
        .phy_rx_dv(1'b0),
        .phy_rx_er(1'b0),
        .phy_txd(tse_phy_txd),
        .phy_tx_en(tse_phy_tx_en),
        .phy_tx_er(tse_phy_tx_er),
        .phy_mdc(tse_phy_mdc),
        .phy_mdio_in(1'b1),
        .phy_mdio_out(tse_phy_mdio_out),
        .phy_mdio_oe(tse_phy_mdio_oe),
        .phy_reset_n(tse_phy_reset_n)
    );

    wire unused_tse_wrapper_phy; // unused 信号. 和上一个文件相似，这里集中标记了一些当前没有实际使用的信号。注意，tse_mac_wrapper 自身的一些 PHY 接口没有直接连接开发板，因为当前设计中真正的 MII 与 Intel TSE 连接由前面的 tse_mii_board_if 负责
    assign unused_tse_wrapper_phy = tse_phy_txd[0] ^ tse_phy_tx_en ^
                                tse_phy_tx_er ^ tse_phy_mdc ^
                                tse_phy_mdio_out ^ tse_phy_mdio_oe ^
                                tse_phy_reset_n ^ tse_eth_mode ^ tse_ena_10;

endmodule

// ============================================================
// data_mem.sv — SoC 数据存储与外围设备集成模块
//
// 1. 作为 RISC-V CPU Mem_stage 的统一访存接口。
//
// 2. 通过 MMIO 机制，使 CPU 能够使用普通 Load/Store
//    指令访问 RAM、UART、Timer、GPIO、MDIO、TSE 和 DMA。
//
// 3. 实例化 simple_bus，负责地址译码、读写使能分配
//    和读取数据的多路选择。
//
// 4. 使用 Request/Response 握手机制，管理访问时序。
//    同步 RAM 读取比普通 MMIO 读取多等待一个时钟周期。
//
// 5. 实例化 Packet DMA，使其能够通过专用接口在
//    Data RAM 与 Ethernet Packet Buffer 之间搬运数据，
//    减少 CPU 参与逐字数据复制的工作量。
//
// 6. 通过 CSR 接口控制 Ethernet MAC，
//    通过 Avalon-ST 接口传输网络数据。
//
// 7. 支持 DE2-115 实际开发板与仿真环境两种配置。
//
// 8. 本模块主要负责硬件集成、信号连接和响应控制，
//    具体的 RAM、DMA 和网络处理逻辑由各子模块实现。
// ============================================================
