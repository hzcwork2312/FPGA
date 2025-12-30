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
-- 实体名称: neuron_subtractive
-- 功能描述: LIF（Leaky Integrate-and-Fire）神经元模型 - 减法复位版本
--
-- LIF神经元数学模型：
--   dV/dt = -V/τ + W_exc·S_exc - W_inh·S_inh
--   当 V > V_th 时：发放脉冲，V = V - V_th (subtractive reset)
--
-- 离散化实现（每个时钟周期）：
--   1. 泄漏(Leak): V = V - V/2^shift  (近似 V = V×(1-1/2^shift))
--   2. 兴奋(Excite): V = V + W_exc (当有兴奋输入时)
--   3. 抑制(Inhibit): V = V - W_inh (当有抑制输入时)
--   4. 发放(Fire): 如果V > V_th，输出脉冲，V = V - V_th
--
-- 设计特点：
--   - 采用数据通路(DP)和控制单元(CU)分离的设计
--   - 使用状态机控制不同的计算模式
--   - 通过移位实现高效的泄漏计算（避免除法）
-------------------------------------------------------------------------------
entity neuron_subtractive is
    generic (
        neuron_bit_width      : integer := 9;   -- 膜电位位宽（9位有符号数）
        inh_weights_bit_width : integer := 6;   -- 抑制权重位宽
        exc_weights_bit_width : integer := 6;   -- 兴奋权重位宽
        shift                 : integer := 4    -- 泄漏移位量（决定泄漏率=1/2^4）
    );
    port (
        -- ========== 参数输入 ==========
        v_th       : in signed(neuron_bit_width-1 downto 0);       -- 发放阈值
        inh_weight : in signed(inh_weights_bit_width-1 downto 0);  -- 当前抑制权重
        exc_weight : in signed(exc_weights_bit_width-1 downto 0);  -- 当前兴奋权重
        
        -- ========== 控制信号 ==========
        clk        : in std_logic;     -- 时钟
        rst_n      : in std_logic;     -- 复位（低有效）
        restart    : in std_logic;     -- 重启信号（新时间步开始）
        
        -- ========== 输入脉冲信号 ==========
        exc        : in std_logic;     -- 兴奋输入指示（1=有兴奋输入要处理）
        inh        : in std_logic;     -- 抑制输入指示（1=有抑制输入要处理）
        exc_spike  : in std_logic;     -- 兴奋脉冲（1=有脉冲，用于权重掩码）
        inh_spike  : in std_logic;     -- 抑制脉冲（1=有脉冲，用于权重掩码）
        
        -- ========== 输出信号 ==========
        neuron_ready : out std_logic;  -- 神经元就绪（1=空闲，可接受新输入）
        out_spike    : out std_logic   -- 输出脉冲（1=发放脉冲）
    );
end entity neuron_subtractive;

architecture behavior of neuron_subtractive is

    -------------------------------------------------------------------------------
    -- 组件声明
    -------------------------------------------------------------------------------
    
    -- 组件1: 神经元数据通路
    -- 功能：实现膜电位V的计算和更新
    component neuron_dp_subtractive is
        generic (
            neuron_bit_width : integer := 9;
            inh_weights_bit_width : integer := 6;
            exc_weights_bit_width : integer := 6;
            shift : integer := 4
        );
        port (
            v_th : in signed(neuron_bit_width-1 downto 0);
            inh_weight : in signed(inh_weights_bit_width-1 downto 0);
            exc_weight : in signed(exc_weights_bit_width-1 downto 0);
            clk : in std_logic;
            update_sel : in std_logic_vector(1 downto 0);
            add_or_sub : in std_logic;
            v_en : in std_logic;
            v_rst_n : in std_logic;
            exceed_v_th : out std_logic
        );
    end component;

    -- 组件2: 神经元控制单元
    -- 功能：状态机控制，根据输入决定执行何种操作
    component neuron_cu_subtractive is
        port (
            clk : in std_logic;
            rst_n : in std_logic;
            restart : in std_logic;
            exc : in std_logic;
            inh : in std_logic;
            exceed_v_th : in std_logic;
            update_sel : out std_logic_vector(1 downto 0);
            add_or_sub : out std_logic;
            v_en : out std_logic;
            v_rst_n : out std_logic;
            neuron_ready : out std_logic;
            out_spike : out std_logic
        );
    end component;

    -- 组件3: AND掩码
    -- 功能：实现权重×脉冲的乘法（用AND门替代乘法器）
    --      当脉冲=0时，输出0；当脉冲=1时，输出权重值
    component and_mask is
        generic (
            N : integer := 8
        );
        port (
            input_bits : in signed(N-1 downto 0);
            mask_bit : in std_logic;
            output_bits : out signed(N-1 downto 0)
        );
    end component;

    -------------------------------------------------------------------------------
    -- 内部信号声明
    -------------------------------------------------------------------------------
    signal update_sel        : std_logic_vector(1 downto 0);         -- 更新源选择信号（选择加什么）
    signal add_or_sub        : std_logic;                            -- 加减选择（0=加，1=减）
    signal v_en              : std_logic;                            -- 膜电位寄存器使能
    signal v_rst_n           : std_logic;                            -- 膜电位寄存器复位
    signal exceed_v_th       : std_logic;                            -- 超过阈值标志
    signal masked_inh_weight : signed(inh_weights_bit_width-1 downto 0);  -- 掩码后的抑制权重
    signal masked_exc_weight : signed(exc_weights_bit_width-1 downto 0);  -- 掩码后的兴奋权重

begin

    -------------------------------------------------------------------------------
    -- 数据通路实例化
    -- 功能：执行膜电位V的算术运算
    --      V的更新公式：V_new = V ± update
    --      update可以是：V_th, V>>shift, W_exc, W_inh
    -------------------------------------------------------------------------------
    datapath : neuron_dp_subtractive
        generic map(
            neuron_bit_width      => neuron_bit_width,
            inh_weights_bit_width => inh_weights_bit_width,
            exc_weights_bit_width => exc_weights_bit_width,
            shift                 => shift
        )
        port map(
            v_th       => v_th,                -- 阈值输入
            inh_weight => masked_inh_weight,   -- 掩码后的抑制权重
            exc_weight => masked_exc_weight,   -- 掩码后的兴奋权重
            clk        => clk,
            update_sel => update_sel,          -- 从CU来的选择信号
            add_or_sub => add_or_sub,          -- 从CU来的加减控制
            v_en       => v_en,                -- 从CU来的使能信号
            v_rst_n    => v_rst_n,             -- 从CU来的复位信号
            exceed_v_th => exceed_v_th         -- 输出给CU的比较结果
        );

    -------------------------------------------------------------------------------
    -- 控制单元实例化
    -- 功能：状态机，根据输入情况决定执行哪种操作
    --      状态包括：idle, init, excite, inhibit, leak, fire
    -------------------------------------------------------------------------------
    control_unit : neuron_cu_subtractive
        port map(
            clk          => clk,
            rst_n        => rst_n,
            restart      => restart,
            exc          => exc,               -- 输入：兴奋指示
            inh          => inh,               -- 输入：抑制指示
            exceed_v_th  => exceed_v_th,       -- 输入：超过阈值标志
            update_sel   => update_sel,        -- 输出：选择更新源
            add_or_sub   => add_or_sub,        -- 输出：加减控制
            v_en         => v_en,              -- 输出：使能V更新
            v_rst_n      => v_rst_n,           -- 输出：复位V
            neuron_ready => neuron_ready,      -- 输出：就绪标志
            out_spike    => out_spike          -- 输出：脉冲信号
        );

    -------------------------------------------------------------------------------
    -- 兴奋权重掩码
    -- 功能：实现 masked_exc_weight = exc_weight × exc_spike
    --      当exc_spike=0时，输出0（没有脉冲，权重不起作用）
    --      当exc_spike=1时，输出exc_weight（有脉冲，使用权重）
    -------------------------------------------------------------------------------
    exc_mask : and_mask
        generic map(
            N => exc_weights_bit_width         -- 6位权重
        )
        port map(
            input_bits  => exc_weight,         -- 原始兴奋权重
            mask_bit    => exc_spike,          -- 脉冲掩码（0或1）
            output_bits => masked_exc_weight   -- 掩码后的权重
        );

    -------------------------------------------------------------------------------
    -- 抑制权重掩码
    -- 功能：实现 masked_inh_weight = inh_weight × inh_spike
    --      原理同上，用AND门实现乘法
    -------------------------------------------------------------------------------
    inh_mask : and_mask
        generic map(
            N => inh_weights_bit_width         -- 6位权重
        )
        port map(
            input_bits  => inh_weight,         -- 原始抑制权重
            mask_bit    => inh_spike,          -- 脉冲掩码（0或1）
            output_bits => masked_inh_weight   -- 掩码后的权重
        );

-------------------------------------------------------------------------------
-- 架构结束
--
-- 工作流程总结：
--   1. CU检测输入情况（exc, inh, exceed_v_th）
--   2. CU决定执行何种操作（excite/inhibit/leak/fire）
--   3. CU发出控制信号（update_sel, add_or_sub, v_en等）
--   4. DP根据控制信号更新膜电位V
--   5. DP将V与V_th比较，反馈给CU
--   6. 循环直到处理完所有输入
-------------------------------------------------------------------------------
end architecture behavior;

