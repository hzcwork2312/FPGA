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


-- 引入IEEE标准逻辑库
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;               -- 用于signed类型
-- 引入工作库中的spiker包
library work;
use work.spiker_pkg.all;

-- ============================================================================
-- 实体名称: layer_10_neurons_128_inputs (神经元层)
-- 功能描述: 实现包含10个LIF神经元的脉冲神经网络层
--          支持128个兴奋性输入和10个抑制性输入
-- 
-- 架构组成:
--   1. 多输入控制器 (multi_input_128_exc_10_inh): 协调输入脉冲处理
--   2. 10个神经元 (neuron_none): 并行处理输入并生成输出脉冲
--   3. 兴奋性权重存储器 (ROM 128x10): 存储128个输入到10个神经元的权重
--   4. 抑制性权重存储器 (ROM 10x10): 存储10个抑制性输入的权重
--   5. 地址转换器 (addr_converter): 转换计数器地址到ROM地址
--   6. 同步屏障 (barrier): 同步采样所有神经元的输出脉冲
-- 
-- 工作流程:
--   输入脉冲 -> 多输入控制器 -> 逐个遍历输入 -> 神经元累积权重 
--   -> 检查阈值 -> 可能发放脉冲 -> 屏障采样 -> 输出到下一层
-- 
-- 典型应用: 多层脉冲神经网络中的隐藏层或输出层
-- ============================================================================
entity layer_10_neurons_128_inputs is
    generic (
        -- ========== 输入规模参数 ==========
        n_exc_inputs : integer := 128;           -- 兴奋性输入数量（前一层神经元数）
        n_inh_inputs : integer := 10;            -- 抑制性输入数量（侧向抑制）
        
        -- ========== 计数器位宽参数 ==========
        exc_cnt_bitwidth : integer := 7;         -- 兴奋性计数器位宽（2^7=128）
        inh_cnt_bitwidth : integer := 4;         -- 抑制性计数器位宽（2^4=16>10）
        
        -- ========== 神经元参数 ==========
        neuron_bit_width : integer := 9;         -- 膜电位位宽（有符号9位，范围-256~255）
        inh_weights_bit_width : integer := 6;    -- 抑制性权重位宽（有符号6位）
        exc_weights_bit_width : integer := 6;    -- 兴奋性权重位宽（有符号6位）
        shift : integer := 4                     -- 泄漏右移位数（除以16）
    );
    port (
        -- ========== 时钟和复位信号 ==========
        clk : in std_logic;                      -- 系统时钟信号
        rst_n : in std_logic;                    -- 异步低有效复位信号
        
        -- ========== 控制输入信号 ==========
        start : in std_logic;                    -- 启动信号，触发输入处理
        restart : in std_logic;                  -- 重启信号，复位神经元状态
        
        -- ========== 输入脉冲向量 ==========
        exc_spikes : in std_logic_vector(n_exc_inputs-1 downto 0);  -- 兴奋性输入脉冲（128位）
        inh_spikes : in std_logic_vector(n_inh_inputs-1 downto 0);  -- 抑制性输入脉冲（10位）
        
        -- ========== 输出信号 ==========
        ready : out std_logic;                   -- 就绪信号，表示层可接受新输入
        out_spikes : out std_logic_vector(9 downto 0)  -- 输出脉冲向量（10个神经元）
    );
end entity layer_10_neurons_128_inputs;

-- ============================================================================
-- 架构名称: behavior
-- 功能描述: 采用结构化设计，通过组件例化实现完整的神经元层
-- 设计模式: 数据并行 + 时分复用
--   - 空间并行: 10个神经元并行计算
--   - 时间复用: 128个输入串行处理（由multi_input控制）
-- ============================================================================
architecture behavior of layer_10_neurons_128_inputs is

    -- ========================================================================
    -- 常量定义: 神经元阈值
    -- 说明: 每个神经元可配置独立的发放阈值V_threshold
    -- 格式: 9位有符号数，"000100000" = 32 (十进制)
    -- 作用: 当神经元膜电位 V >= v_th 时，神经元发放脉冲
    -- 可调优: 不同神经元可设置不同阈值以实现异构网络
    -- ========================================================================
    constant v_th_0 : signed(neuron_bit_width-1 downto 0) := "000100000";  -- 神经元0阈值 = 32
    constant v_th_1 : signed(neuron_bit_width-1 downto 0) := "000100000";  -- 神经元1阈值 = 32
    constant v_th_2 : signed(neuron_bit_width-1 downto 0) := "000100000";  -- 神经元2阈值 = 32
    constant v_th_3 : signed(neuron_bit_width-1 downto 0) := "000100000";  -- 神经元3阈值 = 32
    constant v_th_4 : signed(neuron_bit_width-1 downto 0) := "000100000";  -- 神经元4阈值 = 32
    constant v_th_5 : signed(neuron_bit_width-1 downto 0) := "000100000";  -- 神经元5阈值 = 32
    constant v_th_6 : signed(neuron_bit_width-1 downto 0) := "000100000";  -- 神经元6阈值 = 32
    constant v_th_7 : signed(neuron_bit_width-1 downto 0) := "000100000";  -- 神经元7阈值 = 32
    constant v_th_8 : signed(neuron_bit_width-1 downto 0) := "000100000";  -- 神经元8阈值 = 32
    constant v_th_9 : signed(neuron_bit_width-1 downto 0) := "000100000";  -- 神经元9阈值 = 32

    -- ========================================================================
    -- 组件声明: multi_input_128_exc_10_inh (多输入控制器)
    -- 功能: 协调128个兴奋性输入和10个抑制性输入的处理流程
    -- 工作方式:
    --   1. 采样输入脉冲向量（exc_spikes, inh_spikes）
    --   2. 判断哪些输入有脉冲（通过exc_spike, inh_spike指示）
    --   3. 使用计数器（exc_cnt, inh_cnt）遍历所有有效输入
    --   4. 控制神经元状态（exc, inh信号）
    --   5. 等待所有神经元就绪（neurons_ready）后采样输出（out_sample）
    -- ========================================================================
    component multi_input_128_exc_10_inh is
        generic (
            n_exc_inputs : integer := 128;       -- 兴奋性输入数量
            n_inh_inputs : integer := 10;        -- 抑制性输入数量
            exc_cnt_bitwidth : integer := 7;     -- 兴奋性计数器位宽
            inh_cnt_bitwidth : integer := 4      -- 抑制性计数器位宽
        );
        port (
            clk : in std_logic;                  -- 时钟
            rst_n : in std_logic;                -- 复位
            restart : in std_logic;              -- 重启命令
            start : in std_logic;                -- 启动命令
            exc_spikes : in std_logic_vector(n_exc_inputs-1 downto 0);  -- 兴奋性输入脉冲向量
            inh_spikes : in std_logic_vector(n_inh_inputs-1 downto 0);  -- 抑制性输入脉冲向量
            neurons_ready : in std_logic;        -- 所有神经元就绪标志
            exc_cnt : out std_logic_vector(exc_cnt_bitwidth - 1 downto 0);  -- 兴奋性输入索引
            inh_cnt : out std_logic_vector(inh_cnt_bitwidth - 1 downto 0);  -- 抑制性输入索引
            ready : out std_logic;               -- 控制器就绪标志
            neuron_restart : out std_logic;      -- 神经元重启信号
            exc : out std_logic;                 -- 兴奋性处理使能
            inh : out std_logic;                 -- 抑制性处理使能
            out_sample : out std_logic;          -- 输出采样信号
            exc_spike : out std_logic;           -- 当前兴奋性输入有脉冲
            inh_spike : out std_logic            -- 当前抑制性输入有脉冲
        );
    end component;

    -- ========================================================================
    -- 组件声明: neuron_none (LIF神经元 - 硬复位型)
    -- 功能: 实现单个LIF神经元的完整功能
    -- 神经元行为:
    --   1. 接收兴奋性/抑制性输入，累积到膜电位
    --   2. 执行泄漏操作（膜电位自然衰减）
    --   3. 检查是否超过阈值，超过则发放脉冲
    --   4. 发放后硬复位到0（reset-to-zero模型）
    -- 参数:
    --   - v_th: 发放阈值（每个神经元可独立配置）
    --   - xxx_weight: 突触权重（从ROM读取）
    --   - shift: 泄漏右移位数（shift=4表示除以16）
    -- ========================================================================
    component neuron_none is
        generic (
            neuron_bit_width : integer := 9;         -- 膜电位位宽
            inh_weights_bit_width : integer := 6;    -- 抑制权重位宽
            exc_weights_bit_width : integer := 6;    -- 兴奋权重位宽
            shift : integer := 4                     -- 泄漏右移位数
        );
        port (
            v_th : in signed(neuron_bit_width-1 downto 0);           -- 发放阈值
            inh_weight : in signed(inh_weights_bit_width-1 downto 0);-- 抑制权重（负值）
            exc_weight : in signed(exc_weights_bit_width-1 downto 0);-- 兴奋权重（正值）
            clk : in std_logic;                      -- 时钟
            rst_n : in std_logic;                    -- 复位
            restart : in std_logic;                  -- 重启信号
            exc : in std_logic;                      -- 兴奋性处理使能
            inh : in std_logic;                      -- 抑制性处理使能
            exc_spike : in std_logic;                -- 当前兴奋性输入有脉冲
            inh_spike : in std_logic;                -- 当前抑制性输入有脉冲
            neuron_ready : out std_logic;            -- 神经元就绪标志
            out_spike : out std_logic                -- 输出脉冲
        );
    end component;

    -- ========================================================================
    -- 组件声明: rom_128x10_exclif2 (兴奋性权重存储器)
    -- 功能: 存储128个输入到10个神经元的兴奋性突触权重
    -- 存储结构: 128行 x 10列，每个权重6位有符号数
    -- 访问方式: 
    --   - 输入地址 addra (0~127)，同时读出10个神经元的权重
    --   - 例如: addra=5 时，读出输入5到神经元0~9的10个权重
    -- 实现: 通常使用FPGA的Block RAM (BRAM)
    -- ========================================================================
    component rom_128x10_exclif2 is
        port (
            clka : in std_logic;                     -- 时钟
            addra : in std_logic_vector(6 downto 0); -- 地址输入（0~127）
            dout_0 : out std_logic_vector(5 downto 0);  -- 神经元0的权重
            dout_1 : out std_logic_vector(5 downto 0);  -- 神经元1的权重
            dout_2 : out std_logic_vector(5 downto 0);  -- 神经元2的权重
            dout_3 : out std_logic_vector(5 downto 0);  -- 神经元3的权重
            dout_4 : out std_logic_vector(5 downto 0);  -- 神经元4的权重
            dout_5 : out std_logic_vector(5 downto 0);  -- 神经元5的权重
            dout_6 : out std_logic_vector(5 downto 0);  -- 神经元6的权重
            dout_7 : out std_logic_vector(5 downto 0);  -- 神经元7的权重
            dout_8 : out std_logic_vector(5 downto 0);  -- 神经元8的权重
            dout_9 : out std_logic_vector(5 downto 0)   -- 神经元9的权重
        );
    end component;

    -- ========================================================================
    -- 组件声明: rom_10x10_inhlif2 (抑制性权重存储器)
    -- 功能: 存储10个抑制性输入到10个神经元的突触权重
    -- 存储结构: 10行 x 10列，每个权重6位有符号数（负值）
    -- 应用场景: 侧向抑制（lateral inhibition）
    --   - 神经元之间相互抑制，增强对比度
    --   - 实现Winner-Take-All (WTA) 竞争机制
    -- ========================================================================
    component rom_10x10_inhlif2 is
        port (
            clka : in std_logic;                     -- 时钟
            addra : in std_logic_vector(3 downto 0); -- 地址输入（0~9）
            dout_0 : out std_logic_vector(5 downto 0);  -- 神经元0的抑制权重
            dout_1 : out std_logic_vector(5 downto 0);  -- 神经元1的抑制权重
            dout_2 : out std_logic_vector(5 downto 0);  -- 神经元2的抑制权重
            dout_3 : out std_logic_vector(5 downto 0);  -- 神经元3的抑制权重
            dout_4 : out std_logic_vector(5 downto 0);  -- 神经元4的抑制权重
            dout_5 : out std_logic_vector(5 downto 0);  -- 神经元5的抑制权重
            dout_6 : out std_logic_vector(5 downto 0);  -- 神经元6的抑制权重
            dout_7 : out std_logic_vector(5 downto 0);  -- 神经元7的抑制权重
            dout_8 : out std_logic_vector(5 downto 0);  -- 神经元8的抑制权重
            dout_9 : out std_logic_vector(5 downto 0)   -- 神经元9的抑制权重
        );
    end component;

    -- ========================================================================
    -- 组件声明: addr_converter (地址转换器)
    -- 功能: 将计数器输出的地址转换为ROM实际需要的地址格式
    -- 作用: 可能实现地址映射、重排或特殊访问模式
    -- 说明: 具体转换逻辑取决于权重存储的组织方式
    -- ========================================================================
    component addr_converter is
        generic (
            N : integer := 7                         -- 地址位宽
        );
        port (
            addr_in : in std_logic_vector(N-1 downto 0);   -- 输入地址（计数器）
            addr_out : out std_logic_vector(N-1 downto 0)  -- 输出地址（ROM）
        );
    end component;

    -- ========================================================================
    -- 组件声明: barrier (同步屏障)
    -- 功能: 在特定时刻同步采样所有神经元的输出脉冲
    -- 作用:
    --   1. 确保输出脉冲在同一时刻采样
    --   2. 提供稳定的输出供下一层读取
    --   3. 解耦层间时序依赖
    -- 工作方式:
    --   - 接收10个神经元的瞬时输出（reg_in）
    --   - 在out_sample信号触发时锁存
    --   - 输出稳定的脉冲向量（reg_out）
    -- ========================================================================
    component barrier is
        generic (
            N : integer := 10                        -- 数据位宽（神经元数量）
        );
        port (
            clk : in std_logic;                      -- 时钟
            rst_n : in std_logic;                    -- 复位
            restart : in std_logic;                  -- 重启
            out_sample : in std_logic;               -- 采样触发信号
            reg_in : in std_logic_vector(N-1 downto 0);   -- 输入脉冲向量
            ready : out std_logic;                   -- 屏障就绪标志
            reg_out : out std_logic_vector(N-1 downto 0)  -- 输出脉冲向量（锁存）
        );
    end component;


    -- ========================================================================
    -- 内部信号定义
    -- 说明: 连接各个组件的内部信号
    -- ========================================================================
    
    -- ===== 控制信号 =====
    signal start_neurons : std_logic;        -- 启动神经元处理（未使用）
    signal neurons_restart : std_logic;      -- 神经元重启信号（未使用）
    signal neurons_ready : std_logic;        -- 所有神经元就绪标志（AND门输出）
    signal exc : std_logic;                  -- 兴奋性处理使能（multi_input -> neurons）
    signal inh : std_logic;                  -- 抑制性处理使能（multi_input -> neurons）
    signal exc_spike : std_logic;            -- 当前兴奋性输入有脉冲（multi_input -> neurons）
    signal inh_spike : std_logic;            -- 当前抑制性输入有脉冲（multi_input -> neurons）
    signal neuron_restart : std_logic;       -- 神经元重启信号（multi_input -> neurons）
    signal out_sample : std_logic;           -- 输出采样信号（multi_input -> barrier）
    
    -- ===== 地址和计数信号 =====
    signal exc_cnt : std_logic_vector(exc_cnt_bitwidth - 1 downto 0);  -- 兴奋性计数器（multi_input -> addr_conv）
    signal inh_cnt : std_logic_vector(inh_cnt_bitwidth - 1 downto 0);  -- 抑制性计数器（multi_input -> addr_conv）
    signal exc_addr : std_logic_vector(exc_cnt_bitwidth - 1 downto 0); -- 兴奋性ROM地址（addr_conv -> ROM）
    signal inh_addr : std_logic_vector(inh_cnt_bitwidth - 1 downto 0); -- 抑制性ROM地址（addr_conv -> ROM）
    
    -- ===== 屏障信号 =====
    signal barrier_ready : std_logic;        -- 屏障就绪标志
    signal out_spikes_inst : std_logic_vector(9 downto 0);  -- 神经元瞬时输出（neurons -> barrier）
    
    -- ===== 神经元0信号 =====
    signal neuron_ready_0 : std_logic;       -- 神经元0就绪标志
    signal inh_weight_0 : std_logic_vector(inh_weights_bit_width-1 downto 0);  -- 神经元0抑制权重
    signal exc_weight_0 : std_logic_vector(exc_weights_bit_width-1 downto 0);  -- 神经元0兴奋权重
    
    -- ===== 神经元1~9信号（重复结构）=====
    signal neuron_ready_1 : std_logic;
    signal inh_weight_1 : std_logic_vector(inh_weights_bit_width-1 downto 0);
    signal exc_weight_1 : std_logic_vector(exc_weights_bit_width-1 downto 0);
    signal neuron_ready_2 : std_logic;
    signal inh_weight_2 : std_logic_vector(inh_weights_bit_width-1 downto 0);
    signal exc_weight_2 : std_logic_vector(exc_weights_bit_width-1 downto 0);
    signal neuron_ready_3 : std_logic;
    signal inh_weight_3 : std_logic_vector(inh_weights_bit_width-1 downto 0);
    signal exc_weight_3 : std_logic_vector(exc_weights_bit_width-1 downto 0);
    signal neuron_ready_4 : std_logic;
    signal inh_weight_4 : std_logic_vector(inh_weights_bit_width-1 downto 0);
    signal exc_weight_4 : std_logic_vector(exc_weights_bit_width-1 downto 0);
    signal neuron_ready_5 : std_logic;
    signal inh_weight_5 : std_logic_vector(inh_weights_bit_width-1 downto 0);
    signal exc_weight_5 : std_logic_vector(exc_weights_bit_width-1 downto 0);
    signal neuron_ready_6 : std_logic;
    signal inh_weight_6 : std_logic_vector(inh_weights_bit_width-1 downto 0);
    signal exc_weight_6 : std_logic_vector(exc_weights_bit_width-1 downto 0);
    signal neuron_ready_7 : std_logic;
    signal inh_weight_7 : std_logic_vector(inh_weights_bit_width-1 downto 0);
    signal exc_weight_7 : std_logic_vector(exc_weights_bit_width-1 downto 0);
    signal neuron_ready_8 : std_logic;
    signal inh_weight_8 : std_logic_vector(inh_weights_bit_width-1 downto 0);
    signal exc_weight_8 : std_logic_vector(exc_weights_bit_width-1 downto 0);
    signal neuron_ready_9 : std_logic;
    signal inh_weight_9 : std_logic_vector(inh_weights_bit_width-1 downto 0);
    signal exc_weight_9 : std_logic_vector(exc_weights_bit_width-1 downto 0);

begin

    -- ========================================================================
    -- 组合逻辑: 全局就绪信号生成
    -- 功能: 将所有神经元的就绪信号和屏障就绪信号进行AND运算
    -- 说明: 只有当所有神经元都就绪且屏障就绪时，整个层才能接受新输入
    -- 作用: 提供给multi_input控制器，用于握手协议
    -- ========================================================================
    neurons_ready <= neuron_ready_0 and neuron_ready_1 and neuron_ready_2 and 
                     neuron_ready_3 and neuron_ready_4 and neuron_ready_5 and 
                     neuron_ready_6 and neuron_ready_7 and neuron_ready_8 and 
                     neuron_ready_9 and barrier_ready;


    -- ========================================================================
    -- 组件例化: multi_input_control (多输入控制器)
    -- 功能: 整个神经元层的主控制器，协调输入处理流程
    -- 
    -- 工作流程:
    --   1. 收到start信号，采样exc_spikes和inh_spikes
    --   2. 判断哪些输入有脉冲，生成exc_spike和inh_spike信号
    --   3. 使用exc_cnt和inh_cnt遍历所有有效输入
    --   4. 控制exc和inh信号，驱动神经元处理
    --   5. 等待neurons_ready信号，确保所有神经元完成处理
    --   6. 发出out_sample信号，触发屏障采样输出
    --   7. 返回ready状态，等待下一次输入
    -- 
    -- 时序关系:
    --   - 每个时钟周期处理一个输入源
    --   - 总处理时间 ≈ 有效输入数量 * 时钟周期
    -- ========================================================================
    multi_input_control : multi_input_128_exc_10_inh
        generic map(
            n_exc_inputs => n_exc_inputs,        -- 传递泛型参数
            n_inh_inputs => n_inh_inputs,
            exc_cnt_bitwidth => exc_cnt_bitwidth,
            inh_cnt_bitwidth => inh_cnt_bitwidth
        )
        port map(
            -- 系统信号
            clk => clk,
            rst_n => rst_n,
            restart => restart,
            start => start,
            
            -- 输入脉冲向量
            exc_spikes => exc_spikes,            -- 外部兴奋性输入
            inh_spikes => inh_spikes,            -- 外部抑制性输入
            
            -- 反馈信号
            neurons_ready => neurons_ready,      -- 所有神经元就绪标志
            
            -- 输出地址/索引
            exc_cnt => exc_cnt,                  -- 兴奋性输入索引（送地址转换器）
            inh_cnt => inh_cnt,                  -- 抑制性输入索引（送地址转换器）
            
            -- 控制输出
            ready => ready,                      -- 层就绪信号（输出到外部）
            neuron_restart => neuron_restart,    -- 神经元重启信号
            exc => exc,                          -- 兴奋性处理使能（送神经元）
            inh => inh,                          -- 抑制性处理使能（送神经元）
            out_sample => out_sample,            -- 输出采样信号（送屏障）
            exc_spike => exc_spike,              -- 当前兴奋性输入有效（送神经元）
            inh_spike => inh_spike               -- 当前抑制性输入有效（送神经元）
        );

    -- ========================================================================
    -- 组件例化: neuron_0 (神经元0)
    -- 功能: 实例化第一个LIF神经元
    -- 
    -- 输入连接:
    --   - v_th: 从常量v_th_0获取阈值（可独立配置）
    --   - exc_weight/inh_weight: 从ROM读取的当前输入的权重
    --   - 控制信号: 来自multi_input控制器的全局控制信号
    --   
    -- 工作方式:
    --   1. 当exc=1且exc_spike=1时，累加exc_weight到膜电位
    --   2. 当inh=1且inh_spike=1时，累加inh_weight到膜电位
    --   3. 当exc=1且inh=1时，执行泄漏操作
    --   4. 当膜电位超过v_th时，发放脉冲（out_spike=1）
    --   5. 发放后膜电位复位到0（硬复位模型）
    -- 
    -- 输出连接:
    --   - neuron_ready: 反馈到neurons_ready组合逻辑
    --   - out_spike: 输出到屏障的reg_in(0)
    -- 
    -- 说明: 所有10个神经元共享相同的控制信号（exc, inh, exc_spike, inh_spike）
    --       但每个神经元有独立的权重、阈值和膜电位
    -- ========================================================================
    neuron_0 : neuron_none
        generic map(
            neuron_bit_width => neuron_bit_width,
            inh_weights_bit_width => inh_weights_bit_width,
            exc_weights_bit_width => exc_weights_bit_width,
            shift => shift
        )
        port map(
            v_th => v_th_0,                      -- 阈值（常量）
            inh_weight => signed(inh_weight_0),  -- 抑制权重（ROM）
            exc_weight => signed(exc_weight_0),  -- 兴奋权重（ROM）
            clk => clk,
            rst_n => rst_n,
            restart => neuron_restart,           -- 重启信号（multi_input）
            exc => exc,                          -- 兴奋使能（multi_input）
            inh => inh,                          -- 抑制使能（multi_input）
            exc_spike => exc_spike,              -- 兴奋脉冲有效（multi_input）
            inh_spike => inh_spike,              -- 抑制脉冲有效（multi_input）
            neuron_ready => neuron_ready_0,      -- 就绪标志（组合逻辑）
            out_spike => out_spikes_inst(0)      -- 输出脉冲（屏障）
        );

    -- ===== 神经元1-9: 与神经元0结构相同，仅权重、阈值和输出索引不同 =====
    neuron_1 : neuron_none
        generic map(
            neuron_bit_width => neuron_bit_width,
            inh_weights_bit_width => inh_weights_bit_width,
            exc_weights_bit_width => exc_weights_bit_width,
            shift => shift
        )
        port map(
            v_th => v_th_1,
            inh_weight => signed(inh_weight_1),
            exc_weight => signed(exc_weight_1),
            clk => clk,
            rst_n => rst_n,
            restart => neuron_restart,
            exc => exc,
            inh => inh,
            exc_spike => exc_spike,
            inh_spike => inh_spike,
            neuron_ready => neuron_ready_1,
            out_spike => out_spikes_inst(1)
        );

    neuron_2 : neuron_none
        generic map(
            neuron_bit_width => neuron_bit_width,
            inh_weights_bit_width => inh_weights_bit_width,
            exc_weights_bit_width => exc_weights_bit_width,
            shift => shift
        )
        port map(
            v_th => v_th_2,
            inh_weight => signed(inh_weight_2),
            exc_weight => signed(exc_weight_2),
            clk => clk,
            rst_n => rst_n,
            restart => neuron_restart,
            exc => exc,
            inh => inh,
            exc_spike => exc_spike,
            inh_spike => inh_spike,
            neuron_ready => neuron_ready_2,
            out_spike => out_spikes_inst(2)
        );

    neuron_3 : neuron_none
        generic map(
            neuron_bit_width => neuron_bit_width,
            inh_weights_bit_width => inh_weights_bit_width,
            exc_weights_bit_width => exc_weights_bit_width,
            shift => shift
        )
        port map(
            v_th => v_th_3,
            inh_weight => signed(inh_weight_3),
            exc_weight => signed(exc_weight_3),
            clk => clk,
            rst_n => rst_n,
            restart => neuron_restart,
            exc => exc,
            inh => inh,
            exc_spike => exc_spike,
            inh_spike => inh_spike,
            neuron_ready => neuron_ready_3,
            out_spike => out_spikes_inst(3)
        );

    neuron_4 : neuron_none
        generic map(
            neuron_bit_width => neuron_bit_width,
            inh_weights_bit_width => inh_weights_bit_width,
            exc_weights_bit_width => exc_weights_bit_width,
            shift => shift
        )
        port map(
            v_th => v_th_4,
            inh_weight => signed(inh_weight_4),
            exc_weight => signed(exc_weight_4),
            clk => clk,
            rst_n => rst_n,
            restart => neuron_restart,
            exc => exc,
            inh => inh,
            exc_spike => exc_spike,
            inh_spike => inh_spike,
            neuron_ready => neuron_ready_4,
            out_spike => out_spikes_inst(4)
        );

    neuron_5 : neuron_none
        generic map(
            neuron_bit_width => neuron_bit_width,
            inh_weights_bit_width => inh_weights_bit_width,
            exc_weights_bit_width => exc_weights_bit_width,
            shift => shift
        )
        port map(
            v_th => v_th_5,
            inh_weight => signed(inh_weight_5),
            exc_weight => signed(exc_weight_5),
            clk => clk,
            rst_n => rst_n,
            restart => neuron_restart,
            exc => exc,
            inh => inh,
            exc_spike => exc_spike,
            inh_spike => inh_spike,
            neuron_ready => neuron_ready_5,
            out_spike => out_spikes_inst(5)
        );

    neuron_6 : neuron_none
        generic map(
            neuron_bit_width => neuron_bit_width,
            inh_weights_bit_width => inh_weights_bit_width,
            exc_weights_bit_width => exc_weights_bit_width,
            shift => shift
        )
        port map(
            v_th => v_th_6,
            inh_weight => signed(inh_weight_6),
            exc_weight => signed(exc_weight_6),
            clk => clk,
            rst_n => rst_n,
            restart => neuron_restart,
            exc => exc,
            inh => inh,
            exc_spike => exc_spike,
            inh_spike => inh_spike,
            neuron_ready => neuron_ready_6,
            out_spike => out_spikes_inst(6)
        );

    neuron_7 : neuron_none
        generic map(
            neuron_bit_width => neuron_bit_width,
            inh_weights_bit_width => inh_weights_bit_width,
            exc_weights_bit_width => exc_weights_bit_width,
            shift => shift
        )
        port map(
            v_th => v_th_7,
            inh_weight => signed(inh_weight_7),
            exc_weight => signed(exc_weight_7),
            clk => clk,
            rst_n => rst_n,
            restart => neuron_restart,
            exc => exc,
            inh => inh,
            exc_spike => exc_spike,
            inh_spike => inh_spike,
            neuron_ready => neuron_ready_7,
            out_spike => out_spikes_inst(7)
        );

    neuron_8 : neuron_none
        generic map(
            neuron_bit_width => neuron_bit_width,
            inh_weights_bit_width => inh_weights_bit_width,
            exc_weights_bit_width => exc_weights_bit_width,
            shift => shift
        )
        port map(
            v_th => v_th_8,
            inh_weight => signed(inh_weight_8),
            exc_weight => signed(exc_weight_8),
            clk => clk,
            rst_n => rst_n,
            restart => neuron_restart,
            exc => exc,
            inh => inh,
            exc_spike => exc_spike,
            inh_spike => inh_spike,
            neuron_ready => neuron_ready_8,
            out_spike => out_spikes_inst(8)
        );

    neuron_9 : neuron_none
        generic map(
            neuron_bit_width => neuron_bit_width,
            inh_weights_bit_width => inh_weights_bit_width,
            exc_weights_bit_width => exc_weights_bit_width,
            shift => shift
        )
        port map(
            v_th => v_th_9,
            inh_weight => signed(inh_weight_9),
            exc_weight => signed(exc_weight_9),
            clk => clk,
            rst_n => rst_n,
            restart => neuron_restart,
            exc => exc,
            inh => inh,
            exc_spike => exc_spike,
            inh_spike => inh_spike,
            neuron_ready => neuron_ready_9,
            out_spike => out_spikes_inst(9)
        );

    -- ========================================================================
    -- 组件例化: exc_mem (兴奋性权重ROM)
    -- 功能: 存储128个输入到10个神经元的兴奋性突触权重矩阵
    -- 
    -- 存储内容: 128行 x 10列 = 1280个权重（通常从.coe文件初始化）
    -- 访问方式: 给定地址exc_addr，同时输出10个神经元的权重
    -- 
    -- 示例: 
    --   exc_addr = 5 时:
    --     dout_0 = 输入5到神经元0的权重
    --     dout_1 = 输入5到神经元1的权重
    --     ...
    --     dout_9 = 输入5到神经元9的权重
    -- 
    -- 优势: 一次访问获取所有神经元的权重，实现并行处理
    -- ========================================================================
    exc_mem : rom_128x10_exclif2
        port map(
            clka => clk,
            addra => exc_addr,               -- 地址输入（来自地址转换器）
            dout_0 => exc_weight_0,          -- 权重输出到神经元0
            dout_1 => exc_weight_1,          -- 权重输出到神经元1
            dout_2 => exc_weight_2,
            dout_3 => exc_weight_3,
            dout_4 => exc_weight_4,
            dout_5 => exc_weight_5,
            dout_6 => exc_weight_6,
            dout_7 => exc_weight_7,
            dout_8 => exc_weight_8,
            dout_9 => exc_weight_9           -- 权重输出到神经元9
        );

    -- ========================================================================
    -- 组件例化: exc_addr_conv (兴奋性地址转换器)
    -- 功能: 将multi_input的计数器输出转换为ROM地址
    -- 说明: 可能实现地址重映射或特殊访问模式
    -- ========================================================================
    exc_addr_conv : addr_converter
        generic map(
            N => exc_cnt_bitwidth            -- 地址位宽 = 7位
        )
        port map(
            addr_in => exc_cnt,              -- 计数器输出（0~127）
            addr_out => exc_addr             -- ROM地址（转换后）
        );

    -- ========================================================================
    -- 组件例化: inh_mem (抑制性权重ROM)
    -- 功能: 存储10个抑制性输入到10个神经元的权重矩阵
    -- 
    -- 存储内容: 10行 x 10列 = 100个权重
    -- 典型应用: 侧向抑制（Lateral Inhibition）
    --   - 神经元之间相互抑制
    --   - 增强特征对比度
    --   - 实现Winner-Take-All竞争
    -- 
    -- 示例权重模式（对角线抑制）:
    --   神经元0抑制神经元1-9（但不抑制自己）
    --   神经元1抑制神经元0,2-9...
    -- ========================================================================
    inh_mem : rom_10x10_inhlif2
        port map(
            clka => clk,
            addra => inh_addr,               -- 地址输入（来自地址转换器）
            dout_0 => inh_weight_0,          -- 抑制权重输出到神经元0
            dout_1 => inh_weight_1,
            dout_2 => inh_weight_2,
            dout_3 => inh_weight_3,
            dout_4 => inh_weight_4,
            dout_5 => inh_weight_5,
            dout_6 => inh_weight_6,
            dout_7 => inh_weight_7,
            dout_8 => inh_weight_8,
            dout_9 => inh_weight_9           -- 抑制权重输出到神经元9
        );

    -- ========================================================================
    -- 组件例化: inh_addr_conv (抑制性地址转换器)
    -- 功能: 将multi_input的计数器输出转换为ROM地址
    -- ========================================================================
    inh_addr_conv : addr_converter
        generic map(
            N => inh_cnt_bitwidth            -- 地址位宽 = 4位
        )
        port map(
            addr_in => inh_cnt,              -- 计数器输出（0~9）
            addr_out => inh_addr             -- ROM地址（转换后）
        );

    -- ========================================================================
    -- 组件例化: spikes_barrier (输出脉冲同步屏障)
    -- 功能: 在指定时刻同步采样所有神经元的输出脉冲
    -- 
    -- 工作原理:
    --   1. 神经元持续更新out_spikes_inst（瞬时输出）
    --   2. multi_input在适当时刻发出out_sample信号
    --   3. 屏障在时钟上升沿锁存out_spikes_inst到out_spikes
    --   4. out_spikes保持稳定，供下一层读取
    -- 
    -- 重要性:
    --   - 确保下一层读取的是同一时刻的数据
    --   - 避免数据竞争和时序违例
    --   - 实现层间的时序解耦
    -- 
    -- 输出: out_spikes向量（10位），每位代表一个神经元的输出脉冲
    --       例如: out_spikes = "0010000100" 表示神经元2和神经元7发放了脉冲
    -- ========================================================================
    spikes_barrier : barrier
        generic map(
            N => 10                          -- 数据位宽 = 10个神经元
        )
        port map(
            clk => clk,
            rst_n => rst_n,
            restart => restart,              -- 外部重启信号
            out_sample => out_sample,        -- 采样触发（multi_input）
            reg_in => out_spikes_inst,       -- 输入：神经元瞬时输出
            ready => barrier_ready,          -- 屏障就绪标志
            reg_out => out_spikes            -- 输出：锁存的稳定脉冲向量
        );


    -- ========================================================================
    -- 架构结束
    -- 
    -- 模块总结:
    --   本模块实现了一个完整的脉冲神经网络层，包含10个并行LIF神经元。
    --   采用数据并行+时分复用的混合架构，平衡了性能和资源开销。
    -- 
    -- 关键设计特点:
    --   1. 空间并行: 10个神经元同时处理输入，共享控制信号
    --   2. 时间复用: 128个输入串行遍历，节省互连资源
    --   3. 权重共享访问: ROM一次读取输出10个权重，支持并行处理
    --   4. 同步屏障: 确保输出脉冲在同一时刻采样
    --   5. 握手协议: 通过neurons_ready实现可靠的层间通信
    -- 
    -- 性能分析:
    --   - 处理延迟: 约128个时钟周期（最坏情况，所有输入有脉冲）
    --   - 吞吐量: 10个神经元 / 128时钟周期 ≈ 0.078神经元/周期
    --   - 资源占用: 10个神经元 + 1个控制器 + 2个ROM + 1个屏障
    --   - 存储需求: (128×10 + 10×10) × 6位 = 8280位 ≈ 1KB
    -- 
    -- 扩展性:
    --   - 可轻松扩展到更多神经元（修改泛型参数和例化）
    --   - 可配置不同的输入规模和权重精度
    --   - 支持多层级联构建深度脉冲神经网络
    -- 
    -- 典型应用场景:
    --   - MNIST手写数字识别的隐藏层或输出层
    --   - 目标检测网络的特征提取层
    --   - 实时信号处理的滤波器层
    --   - 神经形态计算的基本构建块
    -- 
    -- 数据流示意:
    --   输入脉冲(128+10) → multi_input采样 → 遍历输入 → ROM读权重 
    --   → 神经元并行累积 → 检查阈值 → 可能发放脉冲 → 屏障采样 
    --   → 稳定输出(10) → 下一层
    -- ========================================================================

end architecture behavior;

