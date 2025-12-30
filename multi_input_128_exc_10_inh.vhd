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
library work;
use work.spiker_pkg.all;

-------------------------------------------------------------------------------
-- 实体名称: multi_input_128_exc_10_inh
-- 功能描述: 输出层多输入处理控制器（顶层封装）
--
-- 应用场景: 用于layer_10_neurons_128_inputs（输出层）
--          处理128个兴奋输入（来自隐藏层的输出）
--          处理10个抑制输入（来自输出层自反馈）
--
-- 核心功能:
--   1. 整合控制单元(CU)和数据通路(DP)
--   2. 使用TDM（时分复用）技术串行处理128+10个输入
--   3. 每次选择1个输入，广播到所有10个输出层神经元
--   4. 节省硬件资源：复用多路复用器和计数器
--
-- 工作流程:
--   采样阶段 → 处理128个兴奋输入 → 处理10个抑制输入 → 完成
--
-- 与隐藏层版本的区别:
--   - 兴奋输入：40 → 128（来源从外部输入变为隐藏层输出）
--   - 抑制输入：128 → 10（自反馈规模减小）
--   - 目标神经元：128个 → 10个
-------------------------------------------------------------------------------
entity multi_input_128_exc_10_inh is
    generic (
        n_exc_inputs : integer := 128;      -- 兴奋输入数量（来自隐藏层）
        n_inh_inputs : integer := 10;       -- 抑制输入数量（自反馈）
        exc_cnt_bitwidth : integer := 7;    -- 兴奋计数器位宽（2^7=128）
        inh_cnt_bitwidth : integer := 4     -- 抑制计数器位宽（2^4=16 > 10）
    );
    port (
        -- ========== 时钟和控制信号 ==========
        clk : in std_logic;                 -- 系统时钟
        rst_n : in std_logic;               -- 异步复位，低电平有效
        restart : in std_logic;             -- 时间步重启信号
        start : in std_logic;               -- 开始处理信号
        
        -- ========== 输入数据 ==========
        exc_spikes : in std_logic_vector(n_exc_inputs-1 downto 0);  -- 128位兴奋脉冲（来自隐藏层）
        inh_spikes : in std_logic_vector(n_inh_inputs-1 downto 0);  -- 10位抑制脉冲（自反馈）
        neurons_ready : in std_logic;       -- 所有神经元就绪信号
        
        -- ========== 输出到权重ROM和神经元 ==========
        exc_cnt : out std_logic_vector(exc_cnt_bitwidth - 1 downto 0);  -- 兴奋计数器（ROM地址0-127）
        inh_cnt : out std_logic_vector(inh_cnt_bitwidth - 1 downto 0);  -- 抑制计数器（ROM地址0-9）
        
        -- ========== 控制输出 ==========
        ready : out std_logic;              -- 处理完成标志
        neuron_restart : out std_logic;     -- 神经元重启信号
        exc : out std_logic;                -- 兴奋处理使能
        inh : out std_logic;                -- 抑制处理使能
        out_sample : out std_logic;         -- 输出采样信号（给barrier模块）
        
        -- ========== 脉冲输出（广播到所有10个神经元） ==========
        exc_spike : out std_logic;          -- 当前兴奋脉冲（1位，广播）
        inh_spike : out std_logic           -- 当前抑制脉冲（1位，广播）
    );
end entity multi_input_128_exc_10_inh;

architecture behavior of multi_input_128_exc_10_inh is

    -------------------------------------------------------------------------------
    -- 组件声明：数据通路模块
    -------------------------------------------------------------------------------
    component multi_input_dp_128_exc_10_inh is
        generic (
            n_exc_inputs : integer := 128;
            n_inh_inputs : integer := 10;
            exc_cnt_bitwidth : integer := 7;
            inh_cnt_bitwidth : integer := 4
        );
        port (
            clk : in std_logic;
            exc_spikes : in std_logic_vector(n_exc_inputs-1 downto 0);
            inh_spikes : in std_logic_vector(n_inh_inputs-1 downto 0);
            exc_sample : in std_logic;
            exc_rst_n : in std_logic;
            exc_cnt_en : in std_logic;
            exc_cnt_rst_n : in std_logic;
            inh_sample : in std_logic;
            inh_rst_n : in std_logic;
            inh_cnt_en : in std_logic;
            inh_cnt_rst_n : in std_logic;
            exc_yes : out std_logic;
            exc_spike : out std_logic;
            exc_stop : out std_logic;
            exc_cnt : out std_logic_vector(exc_cnt_bitwidth - 1 downto 0);
            inh_yes : out std_logic;
            inh_spike : out std_logic;
            inh_stop : out std_logic;
            inh_cnt : out std_logic_vector(inh_cnt_bitwidth - 1 downto 0)
        );
    end component;

    -------------------------------------------------------------------------------
    -- 组件声明：控制单元模块（状态机，与隐藏层共享）
    -------------------------------------------------------------------------------
    component multi_input_cu is
        port (
            clk : in std_logic;
            rst_n : in std_logic;
            restart : in std_logic;
            start : in std_logic;
            neurons_ready : in std_logic;
            exc_yes : in std_logic;
            exc_stop : in std_logic;
            inh_yes : in std_logic;
            inh_stop : in std_logic;
            exc_cnt_en : out std_logic;
            exc_cnt_rst_n : out std_logic;
            inh_cnt_en : out std_logic;
            inh_cnt_rst_n : out std_logic;
            exc : out std_logic;
            inh : out std_logic;
            spike_sample : out std_logic;
            spike_rst_n : out std_logic;
            neuron_restart : out std_logic;
            ready : out std_logic
        );
    end component;


    -------------------------------------------------------------------------------
    -- 内部信号：连接控制单元和数据通路
    -------------------------------------------------------------------------------
    signal spike_sample : std_logic;        -- 采样脉冲信号
    signal spike_rst_n : std_logic;         -- 脉冲寄存器复位信号
    signal exc_cnt_en : std_logic;          -- 兴奋计数器使能
    signal exc_cnt_rst_n : std_logic;       -- 兴奋计数器复位
    signal inh_cnt_en : std_logic;          -- 抑制计数器使能
    signal inh_cnt_rst_n : std_logic;       -- 抑制计数器复位
    signal exc_yes : std_logic;             -- 兴奋脉冲检测标志
    signal exc_stop : std_logic;            -- 兴奋处理完成标志
    signal inh_yes : std_logic;             -- 抑制脉冲检测标志
    signal inh_stop : std_logic;            -- 抑制处理完成标志

begin

    -------------------------------------------------------------------------------
    -- 信号连接：输出采样信号给barrier模块
    -------------------------------------------------------------------------------
    out_sample <= spike_sample;

    -------------------------------------------------------------------------------
    -- 数据通路实例化
    -- 功能：实现128个兴奋输入和10个抑制输入的TDM处理
    -------------------------------------------------------------------------------
    datapath : multi_input_dp_128_exc_10_inh
        generic map(
            n_exc_inputs => n_exc_inputs,
            n_inh_inputs => n_inh_inputs,
            exc_cnt_bitwidth => exc_cnt_bitwidth,
            inh_cnt_bitwidth => inh_cnt_bitwidth
        )
        port map(
            clk => clk,
            exc_spikes => exc_spikes,
            inh_spikes => inh_spikes,
            exc_sample => spike_sample,
            exc_rst_n => spike_rst_n,
            exc_cnt_en => exc_cnt_en,
            exc_cnt_rst_n => exc_cnt_rst_n,
            inh_sample => spike_sample,
            inh_rst_n => spike_rst_n,
            inh_cnt_en => inh_cnt_en,
            inh_cnt_rst_n => inh_cnt_rst_n,
            exc_yes => exc_yes,
            exc_spike => exc_spike,
            exc_stop => exc_stop,
            exc_cnt => exc_cnt,
            inh_yes => inh_yes,
            inh_spike => inh_spike,
            inh_stop => inh_stop,
            inh_cnt => inh_cnt
        );

    -------------------------------------------------------------------------------
    -- 控制单元实例化
    -- 功能：状态机控制，协调兴奋和抑制输入的处理顺序
    -- 注意：与隐藏层使用同一个控制单元设计，只是参数不同
    -------------------------------------------------------------------------------
    control_unit : multi_input_cu
        port map(
            clk => clk,
            rst_n => rst_n,
            restart => restart,
            start => start,
            neurons_ready => neurons_ready,
            exc_yes => exc_yes,
            exc_stop => exc_stop,
            inh_yes => inh_yes,
            inh_stop => inh_stop,
            exc_cnt_en => exc_cnt_en,
            exc_cnt_rst_n => exc_cnt_rst_n,
            inh_cnt_en => inh_cnt_en,
            inh_cnt_rst_n => inh_cnt_rst_n,
            exc => exc,
            inh => inh,
            spike_sample => spike_sample,
            spike_rst_n => spike_rst_n,
            neuron_restart => neuron_restart,
            ready => ready
        );


end architecture behavior;

