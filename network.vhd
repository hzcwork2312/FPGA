---------------------------------------------------------------------------------
-- This is free and unencumbered software released into the public domain.
--
-- Anyone is free to copy, modify, publish, use, compile, sell, or
-- distribute this software, either in source code form or as a compiled
-- binary, for any purpose, commercial or non-commercial, and by any
-- means.
--
-- In jurisdictions that recognize copyright laws, the author or authors
-- of this software dedicate any and all copyright interest in the
-- software to the public domain. We make this dedication for the benefit
-- of the public at large and to the detriment of our heirs and
-- successors. We intend this dedication to be an overt act of
-- relinquishment in perpetuity of all present and future rights to this
-- software under copyright law.
--
-- THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND,
-- EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF
-- MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT.
-- IN NO EVENT SHALL THE AUTHORS BE LIABLE FOR ANY CLAIM, DAMAGES OR
-- OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE,
-- ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR
-- OTHER DEALINGS IN THE SOFTWARE.
--
-- For more information, please refer to <http://unlicense.org/>
---------------------------------------------------------------------------------


-------------------------------------------------------------------------------
-- 库引用
-------------------------------------------------------------------------------
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
library work;
use work.spiker_pkg.all;

-------------------------------------------------------------------------------
-- 实体名称: network
-- 功能描述: SNN神经网络核心模块
--
-- 网络结构：
--   输入层：40个输入神经元
--   隐藏层(Layer 0)：128个LIF神经元（带自反馈抑制）
--   输出层(Layer 1)：10个LIF神经元（带自反馈抑制）
--
-- 主要功能：
--   1. 管理73个时间步的循环处理（通过multi_cycle控制器）
--   2. 协调两层神经网络的计算
--   3. 处理层间的前向连接和层内的反馈连接
--   4. 产生时序控制信号（sample, ready等）
--
-- 数据流：
--   in_spikes[40] → Layer0[128] → Layer1[10] → out_spikes[10]
--                      ↑_____________↓            ↑__________↓
--                      自反馈抑制                  自反馈抑制
-------------------------------------------------------------------------------
entity network is
    generic (
        n_cycles            : integer := 73;  -- 时间步总数
        cycles_cnt_bitwidth : integer := 8    -- 时间步计数器位宽
    );
    port (
        -- ========== 时钟和控制 ==========
        clk          : in std_logic;                        -- 系统时钟
        rst_n        : in std_logic;                        -- 复位信号
        start        : in std_logic;                        -- 启动信号
        sample_ready : in std_logic;                        -- 外部数据准备就绪
        
        -- ========== 状态输出 ==========
        ready        : out std_logic;                       -- 73个时间步全部完成
        sample       : out std_logic;                       -- 请求下一时间步数据
        
        -- ========== 数据接口 ==========
        in_spikes    : in std_logic_vector(39 downto 0);    -- 40位并行输入
        out_spikes   : out std_logic_vector(9 downto 0)     -- 10位并行输出
    );
end entity network;

architecture behavior of network is

    -------------------------------------------------------------------------------
    -- 组件声明
    -------------------------------------------------------------------------------
    
    -- 组件1: 多时间步控制器
    -- 功能：管理73个时间步的循环，产生restart和start_all信号
    component multi_cycle is
        generic (
            cycles_cnt_bitwidth : integer := 8;
            n_cycles : integer := 73
        );
        port (
            clk       : in std_logic;
            rst_n     : in std_logic;
            start     : in std_logic;
            all_ready : in std_logic;        -- 所有层就绪信号
            ready     : out std_logic;       -- 处理完成信号
            restart   : out std_logic;       -- 时间步重启信号
            start_all : out std_logic        -- 启动所有层的信号
        );
    end component;

    -- 组件2: Layer 0（隐藏层）
    -- 功能：128个LIF神经元，接收40个兴奋输入和128个抑制反馈
    component layer_128_neurons_40_inputs is
        generic (
            n_exc_inputs          : integer := 40;   -- 兴奋输入数量（外部输入）
            n_inh_inputs          : integer := 128;  -- 抑制输入数量（自反馈）
            exc_cnt_bitwidth      : integer := 6;
            inh_cnt_bitwidth      : integer := 7;
            neuron_bit_width      : integer := 9;
            inh_weights_bit_width : integer := 6;
            exc_weights_bit_width : integer := 6;
            shift                 : integer := 4
        );
        port (
            clk        : in std_logic;
            rst_n      : in std_logic;
            start      : in std_logic;
            restart    : in std_logic;
            exc_spikes : in std_logic_vector(n_exc_inputs-1 downto 0);  -- 兴奋输入
            inh_spikes : in std_logic_vector(n_inh_inputs-1 downto 0);  -- 抑制输入（反馈）
            ready      : out std_logic;
            out_spikes : out std_logic_vector(127 downto 0)             -- 128位输出
        );
    end component;

    -- 组件3: Layer 1（输出层）
    -- 功能：10个LIF神经元，接收128个兴奋输入和10个抑制反馈
    component layer_10_neurons_128_inputs is
        generic (
            n_exc_inputs          : integer := 128;  -- 兴奋输入数量（来自Layer0）
            n_inh_inputs          : integer := 10;   -- 抑制输入数量（自反馈）
            exc_cnt_bitwidth      : integer := 7;
            inh_cnt_bitwidth      : integer := 4;
            neuron_bit_width      : integer := 9;
            inh_weights_bit_width : integer := 6;
            exc_weights_bit_width : integer := 6;
            shift                 : integer := 4
        );
        port (
            clk        : in std_logic;
            rst_n      : in std_logic;
            start      : in std_logic;
            restart    : in std_logic;
            exc_spikes : in std_logic_vector(n_exc_inputs-1 downto 0);  -- 兴奋输入
            inh_spikes : in std_logic_vector(n_inh_inputs-1 downto 0);  -- 抑制输入（反馈）
            ready      : out std_logic;
            out_spikes : out std_logic_vector(9 downto 0)               -- 10位输出
        );
    end component;

    -------------------------------------------------------------------------------
    -- 内部信号声明
    -------------------------------------------------------------------------------
    signal start_all         : std_logic;                      -- 启动所有层的信号
    signal all_ready         : std_logic;                      -- 所有层就绪的组合信号
    signal restart           : std_logic;                      -- 时间步重启信号
    signal layer_0_ready     : std_logic;                      -- Layer0就绪标志
    signal layer_0_feedback  : std_logic_vector(127 downto 0); -- Layer0输出（用于反馈和前向）
    signal layer_1_ready     : std_logic;                      -- Layer1就绪标志
    signal layer_1_feedback  : std_logic_vector(9 downto 0);   -- Layer1输出（用于反馈）
    signal exc_spikes_0_to_1 : std_logic_vector(127 downto 0); -- Layer0到Layer1的连接

begin

    -------------------------------------------------------------------------------
    -- 信号连接：定义模块间的数据流
    -------------------------------------------------------------------------------
    sample             <= start_all;                                        -- 请求新样本
    all_ready          <= sample_ready and layer_0_ready and layer_1_ready; -- 所有就绪条件
    out_spikes         <= layer_1_feedback;                                 -- 最终输出来自Layer1
    exc_spikes_0_to_1  <= layer_0_feedback;                                 -- Layer0→Layer1前向连接

    -------------------------------------------------------------------------------
    -- 多时间步控制器实例化
    -- 功能：管理73个时间步的循环执行
    -------------------------------------------------------------------------------
    multi_cycle_control : multi_cycle
        generic map(
            cycles_cnt_bitwidth => cycles_cnt_bitwidth,  -- 计数器位宽
            n_cycles            => n_cycles              -- 时间步数=73
        )
        port map(
            clk       => clk,
            rst_n     => rst_n,
            start     => start,                          -- 外部启动信号
            all_ready => all_ready,                      -- 所有层就绪时才继续
            ready     => ready,                          -- 输出：处理完成
            restart   => restart,                        -- 输出：每个时间步开始时的重启信号
            start_all => start_all                       -- 输出：启动所有层计算
        );

    -------------------------------------------------------------------------------
    -- Layer 0实例化（隐藏层）
    -- 功能：128个LIF神经元
    -- 输入：
    --   - 兴奋输入：40位外部输入（in_spikes）
    --   - 抑制输入：128位自反馈（layer_0_feedback）
    -- 输出：
    --   - 128位脉冲输出（layer_0_feedback）
    --   - 同时作为自反馈和Layer1的输入
    -------------------------------------------------------------------------------
    layer_0 : layer_128_neurons_40_inputs
        generic map(
            n_exc_inputs          => 40,     -- 40个兴奋输入
            n_inh_inputs          => 128,    -- 128个抑制输入（自反馈）
            exc_cnt_bitwidth      => 6,
            inh_cnt_bitwidth      => 7,
            neuron_bit_width      => 9,
            inh_weights_bit_width => 6,
            exc_weights_bit_width => 6,
            shift                 => 4
        )
        port map(
            clk        => clk,
            rst_n      => rst_n,
            start      => start_all,                 -- 由multi_cycle控制
            restart    => restart,                   -- 时间步重启
            exc_spikes => in_spikes,                 -- 兴奋输入：来自外部（40位）
            inh_spikes => layer_0_feedback,          -- 抑制输入：自己的输出（128位）
            ready      => layer_0_ready,             -- Layer0就绪标志
            out_spikes => layer_0_feedback           -- 输出连到自己的抑制输入（自反馈！）
        );

    -------------------------------------------------------------------------------
    -- Layer 1实例化（输出层）
    -- 功能：10个LIF神经元
    -- 输入：
    --   - 兴奋输入：128位来自Layer0（exc_spikes_0_to_1）
    --   - 抑制输入：10位自反馈（layer_1_feedback）
    -- 输出：
    --   - 10位脉冲输出（layer_1_feedback）
    --   - 同时作为自反馈和网络最终输出
    -------------------------------------------------------------------------------
    layer_1 : layer_10_neurons_128_inputs
        generic map(
            n_exc_inputs          => 128,    -- 128个兴奋输入（来自Layer0）
            n_inh_inputs          => 10,     -- 10个抑制输入（自反馈）
            exc_cnt_bitwidth      => 7,
            inh_cnt_bitwidth      => 4,
            neuron_bit_width      => 9,
            inh_weights_bit_width => 6,
            exc_weights_bit_width => 6,
            shift                 => 4
        )
        port map(
            clk        => clk,
            rst_n      => rst_n,
            start      => start_all,                 -- 由multi_cycle控制
            restart    => restart,                   -- 时间步重启
            exc_spikes => exc_spikes_0_to_1,         -- 兴奋输入：来自Layer0（128位）
            inh_spikes => layer_1_feedback,          -- 抑制输入：自己的输出（10位）
            ready      => layer_1_ready,             -- Layer1就绪标志
            out_spikes => layer_1_feedback           -- 输出连到自己的抑制输入（自反馈！）
        );

-------------------------------------------------------------------------------
-- 架构结束
--
-- 数据流总结：
--   1. in_spikes[40] → Layer0的兴奋输入
--   2. Layer0输出[128] → 分成两路：
--      - 反馈给Layer0自己的抑制输入（自竞争）
--      - 前向传给Layer1的兴奋输入（层间传递）
--   3. Layer1输出[10] → 分成两路：
--      - 反馈给Layer1自己的抑制输入（自竞争）
--      - 作为网络最终输出（out_spikes）
--
-- 控制流总结：
--   multi_cycle控制器产生restart和start_all信号
--   当所有层都ready时，进入下一个时间步
--   73个时间步完成后，输出ready=1
-------------------------------------------------------------------------------
end architecture behavior;

