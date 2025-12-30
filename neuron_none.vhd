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
library work;
use work.spiker_pkg.all;

---------------------------------------------------------------------------------
-- 实体: neuron_none
-- 功能: 完整的LIF神经元实现（归零复位版本）
-- 描述: 这是一个完整的神经元模块，由三个主要部分组成：
--       1. 权重掩码（and_mask）：实现权重×脉冲的乘法
--       2. 控制单元（neuron_cu_none）：状态机，控制神经元行为
--       3. 数据路径（neuron_dp_none）：执行电位的算术运算
--
-- 工作原理：
--   - 当接收到exc/inh请求信号时，控制单元进入相应状态
--   - 权重掩码根据脉冲信号决定是否传递权重（W×spike）
--   - 数据路径根据控制信号更新膜电位V
--   - 当V超过阈值时，控制单元产生输出脉冲并复位V=0
--
-- 复位类型: none（归零复位）
--   发放后：V = 0（电位完全清零）
---------------------------------------------------------------------------------
entity neuron_none is
    generic (
        neuron_bit_width : integer := 9;       // 神经元电位位宽（9位有符号数）
        inh_weights_bit_width : integer := 6;  // 抑制权重位宽
        exc_weights_bit_width : integer := 6;  // 兴奋权重位宽
        shift : integer := 4                   // 泄漏移位量（V>>4实现V/16衰减）
    );
    port (
        -- ========== 参数输入 ==========
        v_th : in signed(neuron_bit_width-1 downto 0);           // 发放阈值
        inh_weight : in signed(inh_weights_bit_width-1 downto 0); // 抑制突触权重
        exc_weight : in signed(exc_weights_bit_width-1 downto 0); // 兴奋突触权重
        
        -- ========== 控制信号 ==========
        clk : in std_logic;                                       // 系统时钟
        rst_n : in std_logic;                                     // 全局复位（低有效）
        restart : in std_logic;                                   // 时间步重启信号
        
        -- ========== 输入请求信号 ==========
        exc : in std_logic;                                       // 兴奋输入请求（1=有输入要处理）
        inh : in std_logic;                                       // 抑制输入请求（1=有输入要处理）
        
        -- ========== 脉冲掩码信号 ==========
        exc_spike : in std_logic;                                 // 兴奋脉冲（用于权重掩码）
        inh_spike : in std_logic;                                 // 抑制脉冲（用于权重掩码）
        
        -- ========== 输出信号 ==========
        neuron_ready : out std_logic;                             // 神经元就绪标志（1=空闲）
        out_spike : out std_logic                                 // 输出脉冲（1=发放）
    );
end entity neuron_none;

architecture behavior of neuron_none is

    ---------------------------------------------------------------------------------
    -- 组件声明：数据路径
    -- 功能：实现神经元膜电位的计算和更新
    -- 说明：包含移位器、加减器、多路复用器、寄存器、比较器等基本运算单元
    ---------------------------------------------------------------------------------
    component neuron_dp_none is
        generic (
            neuron_bit_width : integer := 9;
            inh_weights_bit_width : integer := 6;
            exc_weights_bit_width : integer := 6;
            shift : integer := 4
        );
        port (
            v_th : in signed(neuron_bit_width-1 downto 0);           // 阈值
            inh_weight : in signed(inh_weights_bit_width-1 downto 0); // 抑制权重
            exc_weight : in signed(exc_weights_bit_width-1 downto 0); // 兴奋权重
            clk : in std_logic;                                       // 时钟
            update_sel : in std_logic_vector(1 downto 0);            // 更新源选择（来自CU）
            add_or_sub : in std_logic;                               // 加减控制（来自CU）
            v_en : in std_logic;                                     // 电位寄存器使能（来自CU）
            v_rst_n : in std_logic;                                  // 电位寄存器复位（来自CU）
            exceed_v_th : out std_logic                              // 超过阈值标志（反馈给CU）
        );
    end component;

    ---------------------------------------------------------------------------------
    -- 组件声明：控制单元
    -- 功能：状态机，控制神经元的行为逻辑
    -- 说明：根据输入请求和电位状态，决定执行兴奋/抑制/泄漏/发放等操作
    --       典型状态序列：IDLE → EXCITE/INHIBIT → LEAK → (FIRE) → IDLE
    ---------------------------------------------------------------------------------
    component neuron_cu_none is
        port (
            clk : in std_logic;                           // 时钟
            rst_n : in std_logic;                         // 全局复位
            restart : in std_logic;                       // 时间步重启
            exc : in std_logic;                           // 兴奋输入请求
            inh : in std_logic;                           // 抑制输入请求
            exceed_v_th : in std_logic;                   // 来自DP的超阈值标志
            update_sel : out std_logic_vector(1 downto 0); // 输出到DP：更新源选择
            add_or_sub : out std_logic;                   // 输出到DP：加减控制
            v_en : out std_logic;                         // 输出到DP：使能信号
            v_rst_n : out std_logic;                      // 输出到DP：复位信号
            neuron_ready : out std_logic;                 // 输出到外部：就绪标志
            out_spike : out std_logic                     // 输出到外部：脉冲信号
        );
    end component;

    ---------------------------------------------------------------------------------
    -- 组件声明：AND掩码
    -- 功能：实现权重×脉冲的乘法运算（用逻辑门替代乘法器）
    -- 说明：当mask_bit=0时，输出全0（无脉冲，权重不起作用）
    --       当mask_bit=1时，输出input_bits（有脉冲，使用权重值）
    --       相当于：output = input × mask（逐位AND运算）
    ---------------------------------------------------------------------------------
    component and_mask is
        generic (
            N : integer := 8                              // 数据位宽
        );
        port (
            input_bits : in signed(N-1 downto 0);         // 输入数据（权重）
            mask_bit : in std_logic;                      // 掩码位（脉冲）
            output_bits : out signed(N-1 downto 0)        // 输出数据（掩码后权重）
        );
    end component;

    ---------------------------------------------------------------------------------
    -- 内部信号声明
    ---------------------------------------------------------------------------------
    -- CU与DP之间的控制信号
    signal update_sel : std_logic_vector(1 downto 0);    // 更新源选择：00=0, 01=V/16, 10=W_exc, 11=W_inh
    signal add_or_sub : std_logic;                       // 加减控制：1=加法, 0=减法
    signal v_en : std_logic;                             // 电位寄存器使能
    signal v_rst_n : std_logic;                          // 电位寄存器复位
    signal exceed_v_th : std_logic;                      // 超过阈值标志（DP→CU）
    
    -- 掩码后的权重信号
    signal masked_inh_weight : signed(inh_weights_bit_width-1 downto 0); // 掩码后抑制权重
    signal masked_exc_weight : signed(exc_weights_bit_width-1 downto 0); // 掩码后兴奋权重

begin

    ---------------------------------------------------------------------------------
    -- 数据路径实例化
    -- 功能：执行膜电位V的算术运算
    -- 连接：
    --   输入：阈值v_th、掩码后的权重、时钟、来自CU的控制信号
    --   输出：超阈值标志exceed_v_th（反馈给CU）
    ---------------------------------------------------------------------------------
    datapath : neuron_dp_none
        generic map(
            neuron_bit_width => neuron_bit_width,
            inh_weights_bit_width => inh_weights_bit_width,
            exc_weights_bit_width => exc_weights_bit_width,
            shift => shift
        )
        port map(
            v_th => v_th,                              -- 输入：发放阈值
            inh_weight => masked_inh_weight,           -- 输入：掩码后的抑制权重
            exc_weight => masked_exc_weight,           -- 输入：掩码后的兴奋权重
            clk => clk,                                -- 输入：时钟
            update_sel => update_sel,                  -- 输入：来自CU的选择信号
            add_or_sub => add_or_sub,                  -- 输入：来自CU的加减控制
            v_en => v_en,                              -- 输入：来自CU的使能信号
            v_rst_n => v_rst_n,                        -- 输入：来自CU的复位信号
            exceed_v_th => exceed_v_th                 -- 输出：超阈值标志（反馈给CU）
        );

    ---------------------------------------------------------------------------------
    -- 控制单元实例化
    -- 功能：状态机，根据输入和电位状态决定神经元行为
    -- 连接：
    --   输入：时钟、复位、重启、兴奋/抑制请求、超阈值标志
    --   输出：控制信号（给DP）、就绪信号、输出脉冲
    -- 
    -- 状态转换示例：
    --   IDLE状态 → 接收exc=1 → 转到EXCITE状态
    --   EXCITE状态 → 处理完成 → 转到LEAK状态
    --   LEAK状态 → 检测exceed_v_th=1 → 转到FIRE状态
    --   FIRE状态 → 发放脉冲，复位V=0 → 转到IDLE状态
    ---------------------------------------------------------------------------------
    control_unit : neuron_cu_none
        port map(
            clk => clk,                                -- 输入：时钟
            rst_n => rst_n,                            -- 输入：全局复位
            restart => restart,                        -- 输入：时间步重启
            exc => exc,                                -- 输入：兴奋输入请求
            inh => inh,                                -- 输入：抑制输入请求
            exceed_v_th => exceed_v_th,                -- 输入：来自DP的超阈值标志
            update_sel => update_sel,                  -- 输出：更新源选择（给DP）
            add_or_sub => add_or_sub,                  -- 输出：加减控制（给DP）
            v_en => v_en,                              -- 输出：使能信号（给DP）
            v_rst_n => v_rst_n,                        -- 输出：复位信号（给DP）
            neuron_ready => neuron_ready,              -- 输出：就绪标志（给外部）
            out_spike => out_spike                     -- 输出：脉冲信号（给外部）
        );

    ---------------------------------------------------------------------------------
    -- 兴奋权重掩码实例化
    -- 功能：实现 masked_exc_weight = exc_weight × exc_spike
    -- 原理：当exc_spike=0时，输出0（无脉冲输入）
    --       当exc_spike=1时，输出exc_weight（有脉冲输入，权重生效）
    -- 
    -- 示例：
    --   exc_weight = 010110 (22)，exc_spike = 1 → masked_exc_weight = 010110 (22)
    --   exc_weight = 010110 (22)，exc_spike = 0 → masked_exc_weight = 000000 (0)
    ---------------------------------------------------------------------------------
    exc_mask : and_mask
        generic map(
            N => exc_weights_bit_width                 -- 6位权重
        )
        port map(
            input_bits => exc_weight,                  -- 输入：原始兴奋权重
            mask_bit => exc_spike,                     -- 输入：兴奋脉冲（0或1）
            output_bits => masked_exc_weight           -- 输出：掩码后的权重
        );

    ---------------------------------------------------------------------------------
    -- 抑制权重掩码实例化
    -- 功能：实现 masked_inh_weight = inh_weight × inh_spike
    -- 原理：同上，用AND门实现权重×脉冲的乘法
    -- 
    -- 作用：只有当有实际的脉冲输入时，权重才会被应用到电位计算中
    --       这避免了在无输入时使用乘法器，节省硬件资源
    ---------------------------------------------------------------------------------
    inh_mask : and_mask
        generic map(
            N => inh_weights_bit_width                 -- 6位权重
        )
        port map(
            input_bits => inh_weight,                  -- 输入：原始抑制权重
            mask_bit => inh_spike,                     -- 输入：抑制脉冲（0或1）
            output_bits => masked_inh_weight           -- 输出：掩码后的权重
        );


end architecture behavior;

---------------------------------------------------------------------------------
-- 架构结束
--
-- 总体数据流：
--   1. 外部提供权重和脉冲信号
--   2. and_mask计算：masked_weight = weight × spike
--   3. 外部发出exc/inh请求信号
--   4. CU状态机决定执行何种操作
--   5. CU发出控制信号给DP
--   6. DP根据控制信号更新电位V
--   7. DP比较V与V_th，反馈给CU
--   8. CU根据比较结果可能产生out_spike
--   9. CU输出neuron_ready表示处理完成
--
-- 典型执行序列（完整的输入处理流程）：
--   
--   ===== 场景1：仅兴奋输入 (exc=1, inh=0) =====
--   周期1: exc=1, inh=0 → CU: IDLE → EXCITE
--   周期2: CU在EXCITE状态，设置update_sel=10, v_en=1
--          DP执行 V = V + masked_exc_weight[0]
--   周期3: exc仍为1，CU保持EXCITE状态
--          DP执行 V = V + masked_exc_weight[1]
--   ...（处理所有兴奋输入）
--   周期N: exc=0 → CU: EXCITE → IDLE
--          neuron_ready=1
--
--   ===== 场景2：兴奋+抑制+泄漏（未超阈值）=====
--   阶段1：处理兴奋输入
--   周期1-M: exc=1, inh=0，CU在EXCITE状态
--           V逐步增加
--   
--   阶段2：处理抑制输入
--   周期M+1-N: exc=0, inh=1，CU转到INHIBIT状态
--             V逐步减少
--   
--   阶段3：泄漏检查
--   周期N+1: exc=1, inh=1（表示处理完毕），exceed_v_th=0
--           CU: IDLE → LEAK（因为未超阈值）
--   周期N+2: CU在LEAK状态，update_sel=01, add_or_sub=1, v_en=1
--           DP执行 V = V - V/16（泄漏）
--   周期N+3: CU: LEAK → IDLE，neuron_ready=1
--
--   ===== 场景3：兴奋+抑制+发放（超过阈值）=====
--   周期1-N: 同场景2，处理所有输入
--   周期N+1: exc=1, inh=1，exceed_v_th=1（超过阈值！）
--           CU: IDLE → FIRE
--   周期N+2: CU在FIRE状态，out_spike=1, v_en=1
--           DP执行 V = 0（归零复位，none版本）
--   周期N+3: CU: FIRE → LEAK（形式上的泄漏，V=0-0=0）
--           或 FIRE → IDLE（如果exc=0或inh=0）
--           注：对none版本，此LEAK是形式上完成流程
--               对subtractive版本，此LEAK是实质性的电位衰减
--
--   关键理解：
--   1. exc和inh不是简单的输入信号，而是处理阶段标志
--   2. exc=1, inh=1 是特殊组合，表示"所有输入处理完毕"
--   3. 进入LEAK或FIRE取决于exceed_v_th的值
--   4. 这是由上层multi_input模块精心编排的控制序列
--
-- 硬件特点：
--   - 采用AND门替代乘法器（权重掩码）
--   - 采用移位替代除法（泄漏计算）
--   - 模块化设计（CU+DP分离）
--   - 资源高效（适合FPGA并行实例化）
---------------------------------------------------------------------------------
