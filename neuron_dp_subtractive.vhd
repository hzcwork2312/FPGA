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

-------------------------------------------------------------------------------
-- 实体名称: neuron_dp_subtractive
-- 功能描述: LIF神经元数据通路（Datapath）
--
-- 核心功能：实现膜电位V的更新计算
--   V_new = V ± update
--   
-- update的4种来源（由update_sel选择）：
--   update_sel="00": update = V_th      (发放时减去阈值)
--   update_sel="01": update = V>>shift  (泄漏时减去泄漏量)
--   update_sel="10": update = W_exc     (兴奋时加上权重)
--   update_sel="11": update = W_inh     (抑制时加上负权重)
--
-- 计算流程：
--   V → [shifter] → V_shifted
--   {V_th, V_shifted, W_exc, W_inh} → [MUX] → update
--   V + update (or V - update) → [add_sub] → V_new
--   V_new → [register] → V (保存新的膜电位)
--   V vs V_th → [comparator] → exceed_v_th
-------------------------------------------------------------------------------
entity neuron_dp_subtractive is
    generic (
        neuron_bit_width      : integer := 9;   -- 膜电位位宽（9位有符号数，范围-256~255）
        inh_weights_bit_width : integer := 6;   -- 抑制权重位宽
        exc_weights_bit_width : integer := 6;   -- 兴奋权重位宽
        shift                 : integer := 4    -- 泄漏移位量（V>>4 实现 V/16 的泄漏）
    );
    port (
        -- ========== 输入参数 ==========
        v_th       : in signed(neuron_bit_width-1 downto 0);       -- 发放阈值（threshold）
        inh_weight : in signed(inh_weights_bit_width-1 downto 0);  -- 抑制权重（负值）
        exc_weight : in signed(exc_weights_bit_width-1 downto 0);  -- 兴奋权重（正值）
        
        -- ========== 控制信号（来自CU） ==========
        clk        : in std_logic;                      -- 时钟
        update_sel : in std_logic_vector(1 downto 0);   -- 选择更新源（00/01/10/11）
        add_or_sub : in std_logic;                      -- 加减选择（0=加，1=减）
        v_en       : in std_logic;                      -- 膜电位寄存器使能
        v_rst_n    : in std_logic;                      -- 膜电位寄存器复位
        
        -- ========== 输出状态（反馈给CU） ==========
        exceed_v_th : out std_logic                     -- V是否超过阈值（1=超过）
    );
end entity neuron_dp_subtractive;

architecture behavior of neuron_dp_subtractive is

    -------------------------------------------------------------------------------
    -- 组件声明：数据通路的基本运算单元
    -------------------------------------------------------------------------------
    
    -- 移位器：实现V的右移（用于泄漏计算）
    component shifter is
        generic (
            N : integer := 9;
            shift : integer := 4
        );
        port (
            shifter_in : in signed(N-1 downto 0);
            shifted_out : out signed(N-1 downto 0)
        );
    end component;

    -- 加减器：实现V的加法或减法运算
    component add_sub is
        generic (
            N : integer := 9
        );
        port (
            in0 : in signed(N-1 downto 0);
            in1 : in signed(N-1 downto 0);
            add_or_sub : in std_logic;
            add_sub_out : out signed(N-1 downto 0)
        );
    end component;

    -- 4选1多路复用器：选择更新源（V_th/V_shifted/W_exc/W_inh）
    component mux_4to1_signed is
        generic (
            bitwidth : integer := 9
        );
        port (
            mux_sel : in std_logic_vector(1 downto 0);
            in0 : in signed(bitwidth-1 downto 0);
            in1 : in signed(bitwidth-1 downto 0);
            in2 : in signed(bitwidth-1 downto 0);
            in3 : in signed(bitwidth-1 downto 0);
            mux_out : out signed(bitwidth-1 downto 0)
        );
    end component;

    -- 有符号数寄存器：存储膜电位V
    component reg_signed_sync_rst is
        generic (
            N : integer := 9
        );
        port (
            clk : in std_logic;
            en : in std_logic;
            rst_n : in std_logic;
            reg_in : in signed(N-1 downto 0);
            reg_out : out signed(N-1 downto 0)
        );
    end component;

    -- 大于比较器：判断V是否超过阈值
    component cmp_gt is
        generic (
            N : integer := 9
        );
        port (
            in0 : in signed(N-1 downto 0);
            in1 : in signed(N-1 downto 0);
            cmp_out : out std_logic
        );
    end component;

    -------------------------------------------------------------------------------
    -- 内部信号声明
    -------------------------------------------------------------------------------
    signal update     : signed(neuron_bit_width-1 downto 0);    -- MUX选出的更新值
    signal v_value    : signed(neuron_bit_width-1 downto 0);    -- 加减器的输出
    signal v          : signed(neuron_bit_width-1 downto 0);    -- 当前膜电位
    signal v_shifted  : signed(neuron_bit_width-1 downto 0);    -- 移位后的V（用于泄漏）
    signal in2_signal : signed(neuron_bit_width-1 downto 0);    -- 符号扩展后的兴奋权重
    signal in3_signal : signed(neuron_bit_width-1 downto 0);    -- 符号扩展后的抑制权重

begin

    -------------------------------------------------------------------------------
    -- 权重符号扩展
    -- 功能：将6位权重扩展为9位，保持符号位
    --      例如：6位的 101010 → 9位的 111101010（符号位扩展）
    -------------------------------------------------------------------------------
    in2_signal(neuron_bit_width-1 downto exc_weights_bit_width) <= (others => exc_weight(exc_weights_bit_width-1));
    in2_signal(exc_weights_bit_width-1 downto 0) <= exc_weight;
    in3_signal(neuron_bit_width-1 downto inh_weights_bit_width) <= (others => inh_weight(inh_weights_bit_width-1));
    in3_signal(inh_weights_bit_width-1 downto 0) <= inh_weight;

    -------------------------------------------------------------------------------
    -- 泄漏移位器
    -- 功能：计算V_shifted = V >> shift（算术右移）
    --      例如：V=16, shift=4 → V_shifted = 16>>4 = 1
    --      实现泄漏：V_new = V - V_shifted = V - V/16 = V×(15/16)
    -------------------------------------------------------------------------------
    v_shifter : shifter
        generic map(
            N     => neuron_bit_width,
            shift => shift                     -- 右移4位
        )
        port map(
            shifter_in  => v,                  -- 输入：当前膜电位
            shifted_out => v_shifted           -- 输出：V>>4
        );

    -------------------------------------------------------------------------------
    -- 更新源多路复用器
    -- 功能：根据update_sel选择本次要加到V上的值
    --   "00": 选择V_th (发放脉冲时减去阈值)
    --   "01": 选择V_shifted (泄漏时减去V/16)
    --   "10": 选择W_exc (兴奋输入时加上权重)
    --   "11": 选择W_inh (抑制输入时加上负权重)
    -------------------------------------------------------------------------------
    update_mux : mux_4to1_signed
        generic map(
            bitwidth => neuron_bit_width
        )
        port map(
            mux_sel => update_sel,             -- 选择信号（来自CU）
            in0     => v_th,                   -- 输入0：阈值
            in1     => v_shifted,              -- 输入1：V>>4（泄漏项）
            in2     => in2_signal,             -- 输入2：兴奋权重
            in3     => in3_signal,             -- 输入3：抑制权重
            mux_out => update                  -- 输出：选中的更新值
        );

    -------------------------------------------------------------------------------
    -- 加减器
    -- 功能：根据add_or_sub控制，执行V + update 或 V - update
    --   add_or_sub=0: V_new = V + update (兴奋/抑制)
    --   add_or_sub=1: V_new = V - update (泄漏/发放)
    -------------------------------------------------------------------------------
    update_add_sub : add_sub
        generic map(
            N => neuron_bit_width
        )
        port map(
            in0         => v,                  -- 输入0：当前膜电位
            in1         => update,             -- 输入1：更新值
            add_or_sub  => add_or_sub,         -- 控制：0=加，1=减
            add_sub_out => v_value             -- 输出：新的膜电位值
        );

    -------------------------------------------------------------------------------
    -- 膜电位寄存器
    -- 功能：存储神经元的膜电位状态V
    --      只有当v_en=1时才更新
    --      v_rst_n=0时复位为0
    -------------------------------------------------------------------------------
    v_reg : reg_signed_sync_rst
        generic map(
            N => neuron_bit_width
        )
        port map(
            clk     => clk,
            en      => v_en,                   -- 使能：CU控制何时更新
            rst_n   => v_rst_n,                -- 复位：初始化时清零
            reg_in  => v_value,                -- 输入：新计算的膜电位
            reg_out => v                       -- 输出：当前保存的膜电位
        );

    -------------------------------------------------------------------------------
    -- 发放比较器
    -- 功能：判断V是否超过阈值V_th
    --      exceed_v_th = (V > V_th) ? 1 : 0
    --      结果反馈给CU，决定是否发放脉冲
    -------------------------------------------------------------------------------
    fire_cmp : cmp_gt
        generic map(
            N => neuron_bit_width
        )
        port map(
            in0     => v,                      -- 输入0：当前膜电位
            in1     => v_th,                   -- 输入1：阈值
            cmp_out => exceed_v_th             -- 输出：V > V_th 的结果
        );

-------------------------------------------------------------------------------
-- 架构结束
--
-- 数据通路计算示例：
--   假设：V=50, V_th=16, W_exc=10, shift=4
--
--   泄漏操作：
--     V_shifted = V>>4 = 50>>4 = 3
--     V_new = V - V_shifted = 50 - 3 = 47
--
--   兴奋操作：
--     V_new = V + W_exc = 50 + 10 = 60
--
--   发放操作：
--     V > V_th? 60 > 16? 是！
--     V_new = V - V_th = 60 - 16 = 44
--     out_spike = 1
-------------------------------------------------------------------------------
end architecture behavior;

