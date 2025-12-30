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


library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

---------------------------------------------------------------------------------
-- 实体: neuron_dp_none
-- 功能: 实现无去极化(depolarization)保护的神经元数据路径
-- 描述: 这是一个LIF(Leaky Integrate-and-Fire)神经元模型的硬件实现
--       神经元维护一个膜电位v，可以：
--       1. 接收兴奋性输入(exc_weight)使电位上升
--       2. 接收抑制性输入(inh_weight)使电位下降
--       3. 自然衰减(leaky)使电位趋向于0
--       4. 当电位超过阈值v_th时产生脉冲(spike)
---------------------------------------------------------------------------------
entity neuron_dp_none is
    generic (
        neuron_bit_width : integer := 9;       // 神经元电位的位宽
        inh_weights_bit_width : integer := 6;  // 抑制性权重的位宽
        exc_weights_bit_width : integer := 6;  // 兴奋性权重的位宽
        shift : integer := 4                   // 衰减移位量(右移4位相当于除以16)
    );
    port (
        -- 输入端口
        v_th : in signed(neuron_bit_width-1 downto 0);           // 阈值电位
        inh_weight : in signed(inh_weights_bit_width-1 downto 0); // 抑制性突触权重
        exc_weight : in signed(exc_weights_bit_width-1 downto 0); // 兴奋性突触权重
        clk : in std_logic;                                       // 系统时钟
        update_sel : in std_logic_vector(1 downto 0);            // 更新源选择信号
                                                                  // 00: 零(不更新)
                                                                  // 01: 衰减的电位(v_shifted)
                                                                  // 10: 兴奋性权重(exc_weight)
                                                                  // 11: 抑制性权重(inh_weight)
        add_or_sub : in std_logic;                               // 加减控制(1=加, 0=减)
        v_en : in std_logic;                                     // 电位寄存器使能
        v_rst_n : in std_logic;                                  // 电位寄存器复位(低有效)
        
        -- 输出端口
        exceed_v_th : out std_logic                              // 电位超过阈值标志(神经元发放)
    );
end entity neuron_dp_none;

architecture behavior of neuron_dp_none is

    ---------------------------------------------------------------------------------
    -- 组件声明: shifter
    -- 功能: 算术右移器，用于实现神经元电位的自然衰减
    -- 说明: 将输入的有符号数右移shift位，相当于除以2^shift
    ---------------------------------------------------------------------------------
    component shifter is
        generic (
            N : integer := 9;        // 数据位宽
            shift : integer := 4     // 右移位数
        );
        port (
            shifter_in : in signed(N-1 downto 0);   // 输入数据
            shifted_out : out signed(N-1 downto 0)  // 移位后输出
        );
    end component;

    ---------------------------------------------------------------------------------
    -- 组件声明: add_sub
    -- 功能: 可配置的加法器/减法器
    -- 说明: 根据add_or_sub控制信号执行 in0+in1 或 in0-in1
    ---------------------------------------------------------------------------------
    component add_sub is
        generic (
            N : integer := 9         // 数据位宽
        );
        port (
            in0 : in signed(N-1 downto 0);        // 被加数/被减数
            in1 : in signed(N-1 downto 0);        // 加数/减数
            add_or_sub : in std_logic;            // 1=加法, 0=减法
            add_sub_out : out signed(N-1 downto 0) // 运算结果
        );
    end component;

    ---------------------------------------------------------------------------------
    -- 组件声明: mux_4to1_signed
    -- 功能: 4选1多路复用器(有符号数版本)
    -- 说明: 根据mux_sel选择四个输入之一作为输出
    ---------------------------------------------------------------------------------
    component mux_4to1_signed is
        generic (
            bitwidth : integer := 9  // 数据位宽
        );
        port (
            mux_sel : in std_logic_vector(1 downto 0); // 选择信号
            in0 : in signed(bitwidth-1 downto 0);      // 输入0
            in1 : in signed(bitwidth-1 downto 0);      // 输入1
            in2 : in signed(bitwidth-1 downto 0);      // 输入2
            in3 : in signed(bitwidth-1 downto 0);      // 输入3
            mux_out : out signed(bitwidth-1 downto 0)  // 复用器输出
        );
    end component;

    ---------------------------------------------------------------------------------
    -- 组件声明: reg_signed_sync_rst
    -- 功能: 带同步复位的有符号数寄存器
    -- 说明: 在时钟上升沿，如果rst_n=0则复位为0，否则在en=1时更新数据
    ---------------------------------------------------------------------------------
    component reg_signed_sync_rst is
        generic (
            N : integer := 9         // 数据位宽
        );
        port (
            clk : in std_logic;                       // 时钟信号
            en : in std_logic;                        // 使能信号
            rst_n : in std_logic;                     // 复位信号(低有效)
            reg_in : in signed(N-1 downto 0);         // 寄存器输入
            reg_out : out signed(N-1 downto 0)        // 寄存器输出
        );
    end component;

    ---------------------------------------------------------------------------------
    -- 组件声明: cmp_gt
    -- 功能: 大于比较器
    -- 说明: 比较两个有符号数，如果in0 > in1则输出1，否则输出0
    ---------------------------------------------------------------------------------
    component cmp_gt is
        generic (
            N : integer := 9         // 数据位宽
        );
        port (
            in0 : in signed(N-1 downto 0);  // 比较数0
            in1 : in signed(N-1 downto 0);  // 比较数1
            cmp_out : out std_logic         // 比较结果: in0 > in1
        );
    end component;

    ---------------------------------------------------------------------------------
    -- 内部信号声明
    ---------------------------------------------------------------------------------
    signal update : signed(neuron_bit_width-1 downto 0);    // 从复用器输出的更新值
    signal v_value : signed(neuron_bit_width-1 downto 0);   // 加减运算后的新电位值
    signal v : signed(neuron_bit_width-1 downto 0);         // 当前神经元电位(寄存器输出)
    signal v_shifted : signed(neuron_bit_width-1 downto 0); // 衰减后的电位
    signal in2_signal : signed(neuron_bit_width-1 downto 0); // 兴奋权重符号扩展后的信号
    signal in3_signal : signed(neuron_bit_width-1 downto 0); // 抑制权重符号扩展后的信号

begin

    ---------------------------------------------------------------------------------
    -- 符号扩展逻辑
    -- 功能: 将较窄的权重信号扩展到神经元位宽
    -- 说明: 通过复制符号位来保持有符号数的正确性
    ---------------------------------------------------------------------------------
    -- 兴奋权重符号扩展: 高位填充exc_weight的符号位
    in2_signal(neuron_bit_width-1 downto exc_weights_bit_width) <= (others => exc_weight(exc_weights_bit_width-1));
    in2_signal(exc_weights_bit_width-1 downto 0) <= exc_weight;
    
    -- 抑制权重符号扩展: 高位填充inh_weight的符号位
    in3_signal(neuron_bit_width-1 downto inh_weights_bit_width) <= (others => inh_weight(inh_weights_bit_width-1));
    in3_signal(inh_weights_bit_width-1 downto 0) <= inh_weight;


    ---------------------------------------------------------------------------------
    -- 模块实例化及互连
    ---------------------------------------------------------------------------------
    
    ---------------------------------------------------------------------------------
    -- 实例: v_shifter (移位器)
    -- 功能: 实现电位衰减，将当前电位v右移shift位
    -- 说明: 这模拟了LIF神经元的"泄漏"特性，电位会随时间自然衰减
    --       例如shift=4时，v_shifted = v/16，即衰减到原来的1/16
    ---------------------------------------------------------------------------------
    v_shifter : shifter
        generic map(
            N => neuron_bit_width,
            shift => shift
        )
        port map(
            shifter_in => v,           // 输入: 当前电位
            shifted_out => v_shifted   // 输出: 衰减后电位
        );

    ---------------------------------------------------------------------------------
    -- 实例: update_mux (更新值选择器)
    -- 功能: 根据update_sel选择要应用到神经元的更新值
    -- 输入选择:
    --   sel=00: in0=0          -> 不进行任何更新
    --   sel=01: in1=v_shifted  -> 应用衰减(泄漏)
    --   sel=10: in2=exc_weight -> 应用兴奋性输入(增加电位)
    --   sel=11: in3=inh_weight -> 应用抑制性输入(降低电位)
    ---------------------------------------------------------------------------------
    update_mux : mux_4to1_signed
        generic map(
            bitwidth => neuron_bit_width
        )
        port map(
            mux_sel => update_sel,
            in0 => (others => '0'),    // 输入0: 全零(不更新)
            in1 => v_shifted,          // 输入1: 衰减的电位
            in2 => in2_signal,         // 输入2: 兴奋性权重
            in3 => in3_signal,         // 输入3: 抑制性权重
            mux_out => update          // 输出: 选中的更新值
        );

    ---------------------------------------------------------------------------------
    -- 实例: update_add_sub (电位更新计算)
    -- 功能: 计算新的电位值
    -- 说明: 
    --   - 当add_or_sub=1时: v_value = v + update (用于兴奋输入或其他增加操作)
    --   - 当add_or_sub=0时: v_value = v - update (用于衰减: v - v/16 = 15v/16)
    --   衰减过程: v_new = v - v_shifted = v - v/16 = 15v/16
    ---------------------------------------------------------------------------------
    update_add_sub : add_sub
        generic map(
            N => neuron_bit_width
        )
        port map(
            in0 => v,                  // 输入0: 当前电位
            in1 => update,             // 输入1: 更新值
            add_or_sub => add_or_sub,  // 控制: 加法或减法
            add_sub_out => v_value     // 输出: 计算后的新电位
        );

    ---------------------------------------------------------------------------------
    -- 实例: v_reg (电位寄存器)
    -- 功能: 存储神经元的膜电位
    -- 说明: 
    --   - 在时钟上升沿更新
    --   - v_rst_n=0时复位为0(神经元发放后复位)
    --   - v_en=1时更新为v_value
    --   - 形成反馈回路: v_reg输出v -> 计算 -> v_value -> v_reg输入
    ---------------------------------------------------------------------------------
    v_reg : reg_signed_sync_rst
        generic map(
            N => neuron_bit_width
        )
        port map(
            clk => clk,                // 时钟输入
            en => v_en,                // 使能信号
            rst_n => v_rst_n,          // 复位信号
            reg_in => v_value,         // 输入: 新电位值
            reg_out => v               // 输出: 当前电位(反馈到数据路径)
        );

    ---------------------------------------------------------------------------------
    -- 实例: fire_cmp (发放检测比较器)
    -- 功能: 检测神经元是否应该发放脉冲
    -- 说明: 当当前电位v超过阈值v_th时，输出exceed_v_th=1
    --       这表示神经元产生一个输出脉冲(spike)
    ---------------------------------------------------------------------------------
    fire_cmp : cmp_gt
        generic map(
            N => neuron_bit_width
        )
        port map(
            in0 => v,                  // 输入0: 当前电位
            in1 => v_th,               // 输入1: 阈值电位
            cmp_out => exceed_v_th     // 输出: v > v_th 的比较结果
        );


end architecture behavior;

