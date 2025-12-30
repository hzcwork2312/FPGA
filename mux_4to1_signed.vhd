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
-- 实体: mux_4to1_signed
-- 功能: 4选1多路复用器（有符号数版本）
-- 描述: 根据2位选择信号mux_sel，从4个有符号数输入中选择一个输出
--       这是数字电路中最基本的选择器件，用于数据路径中的信号选择
--
-- 应用场景：
--   在神经元数据路径中，用于选择电位更新的来源：
--   - 常量0或阈值（发放/不更新）
--   - 衰减的电位（泄漏）
--   - 兴奋性权重（兴奋输入）
--   - 抑制性权重（抑制输入）
--
-- 特点：
--   1. 纯组合逻辑，无延迟寄存器
--   2. 支持有符号数（补码表示），可处理负数
--   3. 参数化位宽，适应不同精度需求
--   4. 资源占用小，延迟短
---------------------------------------------------------------------------------
entity mux_4to1_signed is
    generic (
        bitwidth : integer := 9            // 数据位宽（默认9位有符号数，范围-256~255）
    );
    port (
        -- ========== 控制信号 ==========
        mux_sel : in std_logic_vector(1 downto 0);  // 2位选择信号
                                                      // "00": 选择in0
                                                      // "01": 选择in1
                                                      // "10": 选择in2
                                                      // "11": 选择in3
        
        -- ========== 数据输入（4路） ==========
        in0 : in signed(bitwidth-1 downto 0);       // 输入通道0
        in1 : in signed(bitwidth-1 downto 0);       // 输入通道1
        in2 : in signed(bitwidth-1 downto 0);       // 输入通道2
        in3 : in signed(bitwidth-1 downto 0);       // 输入通道3
        
        -- ========== 数据输出 ==========
        mux_out : out signed(bitwidth-1 downto 0)   // 多路复用器输出
                                                      // 输出为4个输入中被选中的那一个
    );
end entity mux_4to1_signed;

architecture behavior of mux_4to1_signed is

begin

    ---------------------------------------------------------------------------------
    -- 进程: selection（选择逻辑）
    -- 类型: 组合逻辑
    -- 功能: 根据mux_sel的值，将对应的输入连接到输出
    -- 敏感信号: mux_sel, in0, in1, in2, in3
    -- 
    -- 工作原理：
    --   这是一个标准的多路复用器实现，使用case语句实现选择逻辑
    --   当mux_sel改变时，输出会立即跟随（组合逻辑，无时钟延迟）
    --   
    -- 真值表：
    --   mux_sel | mux_out
    --   --------|----------
    --     "00"  |   in0
    --     "01"  |   in1
    --     "10"  |   in2
    --     "11"  |   in3
    --
    -- 硬件实现：
    --   - FPGA: 使用LUT（查找表）实现，每个输出位需要1个LUT
    --   - ASIC: 使用传输门或三态门实现
    --   - 延迟: 通常为1个LUT延迟（约1-2ns）
    ---------------------------------------------------------------------------------
    selection : process(mux_sel, in0, in1, in2, in3)
    begin

        case mux_sel is

            -------------------------------------------------------------------------
            -- 选择通道0
            -- 在神经元中的典型用途：
            --   - none版本: 常量0（不更新电位）
            --   - subtractive版本: v_th（发放时减去阈值）
            -------------------------------------------------------------------------
            when "00" =>
                mux_out <= in0;


            -------------------------------------------------------------------------
            -- 选择通道1
            -- 在神经元中的典型用途：
            --   v_shifted（泄漏）: V/16或V>>shift
            --   用于实现LIF神经元的"Leaky"特性
            -------------------------------------------------------------------------
            when "01" =>
                mux_out <= in1;


            -------------------------------------------------------------------------
            -- 选择通道2
            -- 在神经元中的典型用途：
            --   exc_weight（兴奋权重）: 正值，用于增加膜电位
            --   当接收到兴奋性输入脉冲时选择此通道
            -------------------------------------------------------------------------
            when "10" =>
                mux_out <= in2;


            -------------------------------------------------------------------------
            -- 选择通道3（默认）
            -- 在神经元中的典型用途：
            --   inh_weight（抑制权重）: 通常为负值，用于降低膜电位
            --   当接收到抑制性输入脉冲时选择此通道
            -- 
            -- 注意: 使用others捕获"11"以及任何未定义的输入组合
            -------------------------------------------------------------------------
            when others =>
                mux_out <= in3;


        end case;

    end process selection;


end architecture behavior;

---------------------------------------------------------------------------------
-- 架构结束
--
-- 设计特点：
--   1. 纯组合逻辑：输出立即跟随输入变化，无时钟依赖
--   2. 完全并行：4个输入同时准备，瞬间切换
--   3. 低功耗：只有选中的路径有信号传播
--   4. 可综合性好：所有主流FPGA和ASIC工具都能高效综合
--
-- 性能参数（9位宽，典型FPGA）：
--   - 资源消耗: 9个LUT（每位1个）
--   - 传播延迟: 约1-2ns（取决于工艺）
--   - 最高频率: >500MHz（单级MUX）
--   - 功耗: <1mW（动态功耗）
--
-- 有符号数处理：
--   使用IEEE numeric_std库中的signed类型
--   自动处理补码表示的负数
--   例如9位有符号数：
--     正数: 000000000 (0) 到 011111111 (255)
--     负数: 100000000 (-256) 到 111111111 (-1)
--   
--   示例：
--     in0 = 9'b000001010 (10)
--     in1 = 9'b000000011 (3)  
--     in2 = 9'b000001000 (8)
--     in3 = 9'b111111011 (-5, 补码)
--     
--     mux_sel = "11" → mux_out = 9'b111111011 (-5)
--     负数被正确传递！
--
-- 典型应用场景（神经元数据路径）：
--   
--   时钟周期1: 泄漏操作
--     控制单元设置 mux_sel = "01"
--     MUX输出 v_shifted (V/16)
--     加减器执行 V = V - v_shifted
--   
--   时钟周期2: 兴奋输入
--     控制单元设置 mux_sel = "10"
--     MUX输出 exc_weight
--     加减器执行 V = V + exc_weight
--   
--   时钟周期3: 抑制输入
--     控制单元设置 mux_sel = "11"
--     MUX输出 inh_weight (负值)
--     加减器执行 V = V + inh_weight (实际减少)
--
-- 扩展性：
--   - 可通过generic参数调整位宽（bitwidth）
--   - 可扩展为8选1（3位sel）、16选1（4位sel）等
--   - 可级联实现更多输入的选择
---------------------------------------------------------------------------------
