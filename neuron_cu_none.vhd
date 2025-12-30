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
-- 引入工作库中的spiker包，包含神经元状态类型定义（neuron_states）
library work;
use work.spiker_pkg.all;

-- ============================================================================
-- 实体名称: neuron_cu_none (LIF神经元控制单元 - 无泄漏变体)
-- 功能描述: 实现Leaky Integrate-and-Fire (LIF) 脉冲神经元模型的控制逻辑
--          负责协调神经元的状态转换和膜电位更新操作
-- 
-- 神经元模型说明:
--   LIF神经元通过累积输入并与阈值比较来决定是否发放脉冲：
--   1. 接收兴奋性输入 (excitatory) - 增加膜电位
--   2. 接收抑制性输入 (inhibitory) - 减少膜电位
--   3. 泄漏机制 (leak) - 膜电位自然衰减
--   4. 发放机制 (fire) - 当膜电位超过阈值时发放脉冲并复位
-- 
-- 设计特点:
--   - 支持同时处理兴奋性和抑制性输入
--   - 实现泄漏-积分-发放完整流程
--   - 提供灵活的更新源选择机制
-- ============================================================================
entity neuron_cu_none is
    port (
        -- ========== 时钟和复位信号 ==========
        clk : in std_logic;              -- 系统时钟信号
        rst_n : in std_logic;            -- 异步低有效复位信号
        
        -- ========== 控制输入信号 ==========
        restart : in std_logic;          -- 重启信号，触发神经元初始化
        exc : in std_logic;              -- 兴奋性输入使能，指示有兴奋性输入需要处理
        inh : in std_logic;              -- 抑制性输入使能，指示有抑制性输入需要处理
        
        -- ========== 状态反馈信号 ==========
        exceed_v_th : in std_logic;      -- 超过阈值标志，表示膜电位V >= V_threshold
        
        -- ========== 数据通路控制信号 ==========
        update_sel : out std_logic_vector(1 downto 0);  -- 更新源选择信号
                                         -- "00": 脉冲后复位值
                                         -- "01": 泄漏更新（V - leak_value）
                                         -- "10": 兴奋性更新（V + exc_weight）
                                         -- "11": 抑制性更新（V + inh_weight）
        add_or_sub : out std_logic;      -- 加减法选择（0=加法, 1=减法）
        v_en : out std_logic;            -- 膜电位寄存器使能信号
        v_rst_n : out std_logic;         -- 膜电位寄存器复位信号（低有效）
        
        -- ========== 状态输出信号 ==========
        neuron_ready : out std_logic;    -- 神经元就绪信号，表示可接受新输入
        out_spike : out std_logic        -- 输出脉冲信号，高电平表示神经元发放脉冲
    );
end entity neuron_cu_none;

-- ============================================================================
-- 架构名称: behavior
-- 功能描述: 采用三段式状态机设计，实现LIF神经元的控制逻辑
-- 状态数量: 7个（reset, idle, init, excite, inhibit, leak, fire）
-- ============================================================================
architecture behavior of neuron_cu_none is

    -- ========== 内部信号定义 ==========
    signal present_state : neuron_states;    -- 当前状态寄存器，保存神经元的当前状态
    signal next_state : neuron_states;       -- 次态信号，由组合逻辑计算出的下一个状态

begin

    -- ========================================================================
    -- 进程名称: state_transition (状态转换进程)
    -- 类型: 时序逻辑（异步复位）
    -- 功能描述: 实现神经元状态机的状态寄存器，在时钟上升沿更新当前状态
    -- 敏感信号: clk (时钟), rst_n (异步复位)
    -- 说明: 
    --   1. 当复位信号rst_n为低电平时，异步复位到reset状态
    --   2. 在时钟上升沿，将次态next_state同步到当前状态present_state
    --   3. 这是标准的状态寄存器实现
    -- ========================================================================
    state_transition : process(clk, rst_n )
    begin
        -- 异步复位：当复位信号有效（低电平）时，立即进入复位状态
        if rst_n = '0' 
        then
            present_state <= reset;

        -- 时钟上升沿触发：将次态加载到当前状态寄存器
        elsif(clk'event and clk = '1' )
        then
            present_state <= next_state;

        end if;

    end process state_transition;

    -- ========================================================================
    -- 进程名称: state_evaluation (状态评估进程)
    -- 类型: 组合逻辑
    -- 功能描述: 根据当前状态和输入信号，计算神经元的下一个状态
    -- 敏感信号: present_state, restart, exc, inh, exceed_v_th
    -- 
    -- 状态机说明:
    --   本状态机实现LIF神经元的完整行为模型：
    --   1. 初始化流程: reset -> idle 或 idle -> init -> idle
    --   2. 仅兴奋输入: idle -> excite -> excite -> ... -> idle
    --   3. 仅抑制输入: idle -> inhibit -> inhibit -> ... -> idle
    --   4. 兴奋+抑制(未超阈值): idle -> leak -> leak -> ... -> idle
    --   5. 兴奋+抑制(超阈值): idle -> fire -> leak/idle
    --   
    --   核心决策逻辑(在idle状态):
    --   - 优先级1: restart命令 (最高优先级)
    --   - 优先级2: exc && inh && exceed_v_th (发放脉冲)
    --   - 优先级3: exc && inh && !exceed_v_th (泄漏处理)
    --   - 优先级4: exc && !inh (纯兴奋)
    --   - 优先级5: !exc && inh (纯抑制)
    -- ========================================================================
    state_evaluation : process(present_state, restart, exc, inh, exceed_v_th )
    begin

        case present_state is

            -- ================================================================
            -- 状态: reset (复位状态)
            -- 功能: 系统初始化的起始状态
            -- 转换条件: 无条件跳转到idle状态
            -- 说明: 此状态仅在系统复位后的第一个时钟周期出现
            -- ================================================================
            when reset =>
                next_state <= idle;

            -- ================================================================
            -- 状态: idle (空闲状态)
            -- 功能: 神经元就绪，等待输入信号
            -- 转换条件: 根据输入信号组合决定下一状态
            -- 
            -- 决策树:
            --   if restart = 1:
            --       -> init (执行初始化)
            --   elif exc = 1 and inh = 1:
            --       if exceed_v_th = 1:
            --           -> fire (膜电位超过阈值，发放脉冲)
            --       else:
            --           -> leak (膜电位未超过阈值，执行泄漏)
            --   elif exc = 1 and inh = 0:
            --       -> excite (仅处理兴奋性输入)
            --   elif exc = 0 and inh = 1:
            --       -> inhibit (仅处理抑制性输入)
            --   else:
            --       -> idle (无输入，保持空闲)
            -- 
            -- 说明: 
            --   1. 当同时有exc和inh时，说明multi_input模块已完成采样，
            --      需要根据当前膜电位决定是发放脉冲还是执行泄漏
            --   2. 仅有exc时，处理兴奋性输入序列
            --   3. 仅有inh时，处理抑制性输入序列
            -- ================================================================
            when idle =>
                if restart = '1' 
                then
                    next_state <= init;
                else
                    if exc = '1' 
                    then
                        if inh = '1' 
                        then
                            -- 同时有兴奋和抑制输入，检查是否超过阈值
                            if exceed_v_th = '1' 
                            then
                                next_state <= fire;    -- 超过阈值，发放脉冲
                            else
                                next_state <= leak;    -- 未超过阈值，执行泄漏
                            end if;
                        else
                            next_state <= excite;      -- 仅兴奋输入
                        end if;
                    else
                        if inh = '1' 
                        then
                            next_state <= inhibit;     -- 仅抑制输入
                        else
                            next_state <= idle;        -- 无输入
                        end if;
                    end if;
                end if;


            -- ================================================================
            -- 状态: init (初始化状态)
            -- 功能: 复位神经元膜电位
            -- 转换条件: 无条件跳转到idle状态
            -- 说明: 在此状态下，v_rst_n信号被置为低电平一个时钟周期，
            --       触发膜电位寄存器复位到初始值
            -- ================================================================
            when init =>
                next_state <= idle;

            -- ================================================================
            -- 状态: fire (脉冲发放状态)
            -- 功能: 神经元发放输出脉冲，并复位膜电位
            -- 转换条件:
            --   - exc=1 且 inh=1: 继续泄漏处理（脉冲发放后的泄漏过程）
            --   - 其他: 返回idle状态
            -- 说明: 
            --   1. 在此状态下，out_spike信号被置为高电平，表示神经元发放脉冲
            --   2. 同时v_en=1，膜电位被更新（通常复位到某个较低值）
            --   3. 如果输入仍然有效（exc=1, inh=1），则进入leak状态继续处理
            --   4. 这模拟了生物神经元发放脉冲后的不应期和后续处理
            -- ================================================================
            when fire =>
                if exc = '1' and inh = '1' 
                then
                    next_state <= leak;        -- 继续泄漏处理
                else
                    next_state <= idle;        -- 返回空闲
                end if;

            -- ================================================================
            -- 状态: leak (泄漏状态)
            -- 功能: 执行膜电位泄漏（自然衰减）
            -- 转换条件:
            --   - exc=1 且 inh=1: 保持在leak状态，持续泄漏
            --   - 其他: 返回idle状态
            -- 说明: 
            --   1. 泄漏是LIF神经元的重要特性，模拟膜电位的自然衰减
            --   2. 在此状态下，update_sel="01"，add_or_sub='1'（减法）
            --   3. 膜电位按照泄漏速率逐渐减小: V = V - leak_value
            --   4. 只要输入信号保持有效，就持续执行泄漏操作
            -- ================================================================
            when leak =>
                if exc = '1' and inh = '1' 
                then
                    next_state <= leak;        -- 持续泄漏
                else
                    next_state <= idle;        -- 泄漏完成，返回空闲
                end if;

            -- ================================================================
            -- 状态: excite (兴奋状态)
            -- 功能: 处理兴奋性输入，增加膜电位
            -- 转换条件:
            --   - exc=1: 保持在excite状态，继续处理兴奋性输入
            --   - exc=0: 兴奋性输入处理完毕，返回idle状态
            -- 说明: 
            --   1. 在此状态下，update_sel="10"，选择兴奋性权重
            --   2. 膜电位逐步增加: V = V + exc_weight
            --   3. 由multi_input模块控制exc信号，遍历所有兴奋性输入
            --   4. 每个时钟周期处理一个兴奋性输入源
            -- ================================================================
            when excite =>
                if exc = '1' 
                then
                    next_state <= excite;      -- 继续处理兴奋性输入
                else
                    next_state <= idle;        -- 所有兴奋性输入处理完毕
                end if;

            -- ================================================================
            -- 状态: inhibit (抑制状态)
            -- 功能: 处理抑制性输入，减少膜电位
            -- 转换条件:
            --   - inh=1: 保持在inhibit状态，继续处理抑制性输入
            --   - inh=0: 抑制性输入处理完毕，返回idle状态
            -- 说明: 
            --   1. 在此状态下，update_sel="11"，选择抑制性权重
            --   2. 膜电位逐步减少: V = V + inh_weight (注意inh_weight通常为负值)
            --   3. 由multi_input模块控制inh信号，遍历所有抑制性输入
            --   4. 每个时钟周期处理一个抑制性输入源
            -- ================================================================
            when inhibit =>
                if inh = '1' 
                then
                    next_state <= inhibit;     -- 继续处理抑制性输入
                else
                    next_state <= idle;        -- 所有抑制性输入处理完毕
                end if;

            -- ================================================================
            -- 状态: others (非法状态)
            -- 功能: 容错处理，捕获所有未定义的状态
            -- 转换条件: 跳转到reset状态
            -- 说明: 安全机制，防止状态机进入未定义状态导致系统失控
            -- ================================================================
            when others =>
                next_state <= reset;


        end case;

    end process state_evaluation;

    -- ========================================================================
    -- 进程名称: output_evaluation (输出评估进程)
    -- 类型: 组合逻辑 (Moore状态机输出)
    -- 功能描述: 根据当前状态，生成相应的数据通路控制信号
    -- 敏感信号: present_state
    -- 设计方法: 采用默认值 + 特殊状态覆盖的方式，避免产生锁存器
    -- 
    -- 输出信号功能说明:
    --   update_sel: 多路选择器控制，选择膜电位的更新源
    --   add_or_sub: 算术运算类型选择（加法或减法）
    --   v_en: 膜电位寄存器使能，控制何时更新膜电位
    --   v_rst_n: 膜电位寄存器复位（低有效）
    --   out_spike: 输出脉冲信号，指示神经元发放脉冲
    --   neuron_ready: 神经元就绪信号，指示可接受新输入
    -- ========================================================================
    output_evaluation : process(present_state )
    begin
        -- ====================================================================
        -- 默认输出值设置
        -- 说明: 先将所有输出设置为默认（非激活）状态，然后在case语句中
        --       根据具体状态覆盖需要激活的信号。确保组合逻辑完备。
        -- ====================================================================
        update_sel <= "01";         -- 默认选择泄漏更新源
        add_or_sub <= '0';          -- 默认加法运算
        v_en <= '0';                -- 默认禁止膜电位更新
        v_rst_n <= '1';             -- 默认不复位膜电位（高电平表示不复位）
        out_spike <= '0';           -- 默认无输出脉冲
        neuron_ready <= '0';        -- 默认神经元未就绪

        case present_state is

            -- ================================================================
            -- 状态输出: reset
            -- 功能: 复位神经元膜电位
            -- 输出信号:
            --   - v_rst_n = 0: 复位膜电位寄存器到初始值（通常为0或静息电位）
            -- 说明: 系统上电复位时执行
            -- ================================================================
            when reset =>
                v_rst_n <= '0';

            -- ================================================================
            -- 状态输出: idle
            -- 功能: 神经元空闲就绪，可以接受新输入
            -- 输出信号:
            --   - neuron_ready = 1: 向外部模块（如multi_input）指示神经元就绪
            -- 说明: 
            --   1. 这是主要的待机状态
            --   2. multi_input模块在检测到neuron_ready=1时，可以开始输入处理
            --   3. 膜电位保持不变，等待输入激励
            -- ================================================================
            when idle =>
                neuron_ready <= '1';

            -- ================================================================
            -- 状态输出: init
            -- 功能: 执行神经元初始化，复位膜电位
            -- 输出信号:
            --   - v_rst_n = 0: 复位膜电位寄存器
            -- 说明: 响应restart命令，清除旧的膜电位状态
            -- ================================================================
            when init =>
                v_rst_n <= '0';

            -- ================================================================
            -- 状态输出: excite
            -- 功能: 处理兴奋性输入，增加膜电位
            -- 输出信号:
            --   - update_sel = "10": 选择兴奋性权重作为更新源
            --   - v_en = 1: 使能膜电位寄存器，在时钟上升沿更新
            -- 说明: 
            --   1. 数据通路从权重存储器读取兴奋性权重
            --   2. 膜电位更新公式: V_new = V_old + exc_weight
            --   3. add_or_sub=0表示执行加法运算
            -- ================================================================
            when excite =>
                update_sel <= "10";
                v_en <= '1';

            -- ================================================================
            -- 状态输出: inhibit
            -- 功能: 处理抑制性输入，修改膜电位
            -- 输出信号:
            --   - update_sel = "11": 选择抑制性权重作为更新源
            --   - v_en = 1: 使能膜电位寄存器
            -- 说明: 
            --   1. 数据通路从权重存储器读取抑制性权重
            --   2. 膜电位更新公式: V_new = V_old + inh_weight
            --   3. 注意: inh_weight通常为负值，所以实际是减少膜电位
            -- ================================================================
            when inhibit =>
                update_sel <= "11";
                v_en <= '1';

            -- ================================================================
            -- 状态输出: leak
            -- 功能: 执行膜电位泄漏（自然衰减）
            -- 输出信号:
            --   - update_sel = "01": 选择泄漏值作为更新源
            --   - v_en = 1: 使能膜电位寄存器
            --   - add_or_sub = 1: 选择减法运算
            -- 说明: 
            --   1. 泄漏是LIF神经元的核心特性，模拟电容放电
            --   2. 膜电位更新公式: V_new = V_old - leak_value
            --   3. add_or_sub=1明确指定执行减法
            --   4. 泄漏速率决定了神经元的时间常数
            -- ================================================================
            when leak =>
                update_sel <= "01";
                v_en <= '1';
                add_or_sub <= '1';

            -- ================================================================
            -- 状态输出: fire
            -- 功能: 神经元发放脉冲并复位膜电位
            -- 输出信号:
            --   - v_en = 1: 使能膜电位寄存器，执行复位更新
            --   - out_spike = 1: 输出脉冲信号，高电平表示神经元发放
            -- 说明: 
            --   1. out_spike=1持续一个时钟周期，产生脉冲事件
            --   2. v_en=1配合update_sel的默认值，将膜电位复位
            --   3. 复位后的膜电位通常设为静息电位或更低值
            --   4. 这个脉冲可以传递到连接的后续神经元
            -- ================================================================
            when fire =>
                v_en <= '1';
                out_spike <= '1';

            -- ================================================================
            -- 状态输出: others
            -- 功能: 非法状态的安全输出
            -- 输出信号:
            --   - v_rst_n = 0: 复位膜电位
            -- 说明: 在非法状态下，复位神经元以防止错误传播
            -- ================================================================
            when others =>
                v_rst_n <= '0';


        end case;

    end process output_evaluation;

    -- ========================================================================
    -- 架构结束
    -- 
    -- 模块总结:
    --   本控制单元实现了完整的LIF (Leaky Integrate-and-Fire) 神经元模型
    --   的控制逻辑，是脉冲神经网络硬件加速器的核心组件。
    -- 
    -- LIF神经元工作原理:
    --   1. 累积阶段: 接收兴奋性和抑制性输入，累积到膜电位
    --      V(t+1) = V(t) + Σ(w_exc) + Σ(w_inh)
    --   
    --   2. 泄漏阶段: 膜电位自然衰减，模拟电容放电
    --      V(t+1) = V(t) - leak_value
    --   
    --   3. 发放阶段: 当膜电位超过阈值时发放脉冲
    --      if V(t) >= V_threshold:
    --          输出脉冲
    --          V(t) = V_reset (复位电位)
    -- 
    -- 与数据通路的协作:
    --   控制单元 --> update_sel, add_or_sub, v_en --> 数据通路(ALU+寄存器)
    --   数据通路 --> exceed_v_th --> 控制单元(状态判断)
    -- 
    -- 与多输入控制器的协作:
    --   multi_input_cu --> exc, inh --> neuron_cu
    --   neuron_cu --> neuron_ready --> multi_input_cu
    -- 
    -- 性能特点:
    --   - 每个时钟周期处理一个输入源
    --   - 流水线友好的设计
    --   - 低延迟的脉冲响应（1-2个时钟周期）
    --   - 支持任意数量的兴奋性和抑制性输入
    -- 
    -- 生物学意义:
    --   LIF模型虽然简单，但能够捕捉真实神经元的关键特性：
    --   - 累积输入（突触后电位累加）
    --   - 时间衰减（离子通道泄漏）
    --   - 全或无发放（动作电位）
    --   - 不应期（脉冲后恢复）
    -- ========================================================================

end architecture behavior;

