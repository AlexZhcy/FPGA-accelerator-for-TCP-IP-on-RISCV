`include "v40_clock_config.svh" //引入配置文件，这是systemverilog的头文件

// V40 formal 25 MHz DE2-115 top for ENET0 MII mode.
//
// MDIO/MDC ownership remains with the existing mdio_master path. Packet TX is
// driven through the generated Intel TSE 10/100 MII MAC.
module board_top_de2115(   //硬件模块编写，哪些adder，multiplxer都可以用这个写
    input CLOCK_50, 
    input [3:0] KEY,
    input [17:0] SW,
    output [17:0] LEDR,
    output [8:0] LEDG,
    output UART_TXD,  //这里开始是UART的接口串口，UART 全称是 Universal Asynchronous Receiver/Transmitter（通用异步收发器），它可以用于 FPGA 与电脑等设备之间的串行通信。
    input UART_RXD,   //这里的四个是发送，接收数据，请求和允许发送，RISC-V CPU 在运行过程中，可以通过 UART 向电脑输出调试信息
    output UART_RTS,  //当前这个文件中只有 UART 的发送端真正连接到了 CPU 系统，接收端和 CTS 虽然进行了同步，但没有被 CPU 使用。详情看后面代码
    input UART_CTS,
    output ENET0_RST_N,   //这里是以太网接口，这一行是复位PHY芯片
    output ENET0_MDC,
    inout ENET0_MDIO,
    input ENET0_INT_N,
    input ENET0_LINK100,
    output ENET0_GTX_CLK,  //PHY时钟，数据，使能和错误提示，这里是以太网发送信号
    input ENET0_TX_CLK,
    output [3:0] ENET0_TX_DATA,  //当前模式下设置4 bits 是因为标准 100 Mbps MII 模式下，每个传输时钟周期传输 4 bit 数据，时钟频率为 25 MHz。
    output ENET0_TX_EN,
    output ENET0_TX_ER,
    input ENET0_RX_CLK,  //这里是以太网接收信号，
    input [3:0] ENET0_RX_DATA,
    input ENET0_RX_DV,  //data valid
    input ENET0_RX_ER,
    input ENET0_RX_CRS,  //	Carrier Sense，载波侦听
    input ENET0_RX_COL  //Collision，冲突检测
);
// 到这里已经定义好了 FPGA 与外部世界进行交互所需要的主要接口。
    wire cpu_clk;  //这里开始是定义内部连接信号
    // KEY[0] and PLL lock form the asynchronous reset source.  reset_sync
    // then produces cpu_rst_n with synchronous release in the CPU clock domain.
    wire pll_reset;
    wire cpu_rst_n;
    wire pll_locked;  //	PLL 时钟已经稳定锁定
    wire cpu_reset_async_n;  //CPU 异步复位源
    wire halted;  //	CPU 停止运行的状态
    wire mdio_in; //	从 PHY 读取的数据
    wire mdio_drive_low;  //	控制是否将 MDIO 拉低
    wire [17:0] board_sw_sync;  // 同步后的拨码开关信号
    wire [2:0] key31_sync;  //	消抖后的按键信号
    wire [2:0] key31_debounced;
    wire [0:0] key0_sync;
    wire [3:0] board_key_cpu;
    wire [3:0] status_sync;
    wire uart_rxd_sync;
    wire uart_cts_sync;
    wire enet0_int_n_sync;
    wire enet0_link100_sync;

    // altpll uses active-high areset; make that polarity adapter explicit.  //  这里开始是PLL 时钟生成模块
    assign pll_reset = !KEY[0];

    cpu_pll_25m u_cpu_pll_25m (  //    Instantiation（模块实例化）
        .inclk0(CLOCK_50),
        .pll_reset(pll_reset),
        .clk_out(cpu_clk),
        .locked(pll_locked)
    );

    assign cpu_reset_async_n = KEY[0] && pll_locked;  //  这里是 CPU 复位控制,CPU 正常运行需要满足两个条件。- 用户没有按下复位按键。- PLL 已经产生稳定的时钟。

    reset_sync u_cpu_reset_sync (
        .clk(cpu_clk),
        .async_rst_n(cpu_reset_async_n),
        .rst_n(cpu_rst_n)
    );

    sync_2ff #(  // 这里是 输入信号同步，模块用于实现 Two-Flip-Flop Synchronizer（双触发器同步器），防止违反hold setup
        .WIDTH(18),
        .RESET_VALUE(18'b0)
    ) u_sw_sync (
        .clk(cpu_clk),
        .rst_n(cpu_rst_n),
        .async_in(SW),
        .sync_out(board_sw_sync)
    );

    sync_2ff #(
        .WIDTH(3),
        .RESET_VALUE(3'b111)
    ) u_key31_sync (
        .clk(cpu_clk),
        .rst_n(cpu_rst_n),
        .async_in(KEY[3:1]),
        .sync_out(key31_sync)
    );

    debounce #(  //这里是 按键消抖 
        .WIDTH(3),
        .STABLE_CYCLES(`V40_DEBOUNCE_CYCLES),  // 设置需要保持稳定的周期数，具体数值需要查看开头引入的配置文件
        .RESET_VALUE(3'b111)
    ) u_key31_debounce (
        .clk(cpu_clk),
        .rst_n(cpu_rst_n),
        .noisy_in(key31_sync),
        .clean_out(key31_debounced)
    );

    sync_2ff #(  
        .WIDTH(1),
        .RESET_VALUE(1'b1)
    ) u_key0_sync (
        .clk(cpu_clk),
        .rst_n(cpu_rst_n),
        .async_in(KEY[0]), 
        .sync_out(key0_sync)
    );

    sync_2ff #(
        .WIDTH(4),
        .RESET_VALUE(4'b1110)
    ) u_status_sync (
        .clk(cpu_clk),
        .rst_n(cpu_rst_n),
        .async_in({UART_RXD, UART_CTS, ENET0_INT_N, ENET0_LINK100}), //其他输入信号的同步, 这里将四个外部信号组合在一起，统一通过同步器进行处理。
        .sync_out(status_sync)
    );

    assign {uart_rxd_sync, uart_cts_sync, enet0_int_n_sync, enet0_link100_sync} = status_sync;  // 再将这四个信号拆开。这里的 {} 叫作 Concatenation（信号拼接）。
    assign board_key_cpu = {key31_debounced, key0_sync[0]};  // 将三个经过消抖的按键和一个经过同步的复位按键重新组合成 4 bit 信号，提供给 CPU 系统。

    assign ENET0_MDIO = mdio_drive_low ? 1'b0 : 1'bz;  // MDIO 双向接口控制
    assign mdio_in = ENET0_MDIO;  // 负责读取这根信号线上的实际电平。
    assign UART_RTS = 1'b0;
    assign ENET0_GTX_CLK = 1'b0; // Not used by the generated MII 10/100 MAC.

    rv32i_cpu u_rv32i_cpu (  // 这里开始是RISC-V CPU 系统被实例化的地方。RV32I 包含基础的整数运算、逻辑运算、访存、跳转与分支等指令。
        .clk(cpu_clk),
        .rst_n(cpu_rst_n),
        .halted(halted),
        .board_sw(board_sw_sync),
        .board_key(board_key_cpu),
        .board_ledr(LEDR),
        .board_ledg(LEDG),
        .uart_txd(UART_TXD),
        .enet0_rst_n(ENET0_RST_N),  // 这里开始是CPU 与以太网的连接
        .enet0_mdc(ENET0_MDC),
        .enet0_mdio_in(mdio_in),
        .enet0_mdio_drive_low(mdio_drive_low),
        .enet0_tx_clk(ENET0_TX_CLK),
        .enet0_tx_data(ENET0_TX_DATA),
        .enet0_tx_en(ENET0_TX_EN),
        .enet0_tx_er(ENET0_TX_ER),
        .enet0_rx_clk(ENET0_RX_CLK),
        .enet0_rx_data(ENET0_RX_DATA),
        .enet0_rx_dv(ENET0_RX_DV),
        .enet0_rx_er(ENET0_RX_ER),
        .enet0_rx_crs(ENET0_RX_CRS),
        .enet0_rx_col(ENET0_RX_COL),
        .enet0_link100(enet0_link100_sync)
    );

    wire unused_inputs;  // 这里开始是未使用信号的处理
    assign unused_inputs = uart_rxd_sync ^ uart_cts_sync ^ enet0_int_n_sync ^
                           halted;

endmodule
