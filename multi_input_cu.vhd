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
-- 引入工作库中的spiker包，包含状态机类型定义（mi_states）
library work;
use work.spiker_pkg.all;

-- ============================================================================
-- 实体名称: multi_input_cu (多输入控制单元)
-- 功能描述: 神经元网络的多输入控制单元，管理兴奋性(excitatory)和抑制性(inhibitory)
--          突触输入的处理流程。通过有限状态机协调神经元的采样、更新和复位操作。
-- ============================================================================
entity multi_input_cu is
    port (
        -- ========== 时钟和复位信号 ==========
        clk : in std_logic;              -- 系统时钟信号
        rst_n : in std_logic;            -- 异步低有效复位信号
        
        -- ========== 控制输入信号 ==========
        restart : in std_logic;          -- 重启信号，触发神经元初始化
        start : in std_logic;            -- 启动信号，触发脉冲采样和处理
        
        -- ========== 状态反馈信号 ==========
        neurons_ready : in std_logic;    -- 神经元就绪信号，表示神经元已完成当前操作
        exc_yes : in std_logic;          -- 兴奋性输入存在标志，表示有兴奋性脉冲需要处理
        exc_stop : in std_logic;         -- 兴奋性输入结束标志，表示所有兴奋性输入已处理完毕
        inh_yes : in std_logic;          -- 抑制性输入存在标志，表示有抑制性脉冲需要处理
        inh_stop : in std_logic;         -- 抑制性输入结束标志，表示所有抑制性输入已处理完毕
        
        -- ========== 兴奋性计数器控制信号 ==========
        exc_cnt_en : out std_logic;      -- 兴奋性计数器使能信号
        exc_cnt_rst_n : out std_logic;   -- 兴奋性计数器复位信号（低有效）
        
        -- ========== 抑制性计数器控制信号 ==========
        inh_cnt_en : out std_logic;      -- 抑制性计数器使能信号
        inh_cnt_rst_n : out std_logic;   -- 抑制性计数器复位信号（低有效）
        
        -- ========== 神经元操作控制信号 ==========
        exc : out std_logic;             -- 兴奋性输入使能信号，指示当前正在处理兴奋性输入
        inh : out std_logic;             -- 抑制性输入使能信号，指示当前正在处理抑制性输入
        spike_sample : out std_logic;    -- 脉冲采样信号，触发采样输入脉冲
        spike_rst_n : out std_logic;     -- 脉冲复位信号（低有效），复位脉冲缓冲器
        neuron_restart : out std_logic;  -- 神经元重启信号，触发神经元重新初始化
        
        -- ========== 状态输出信号 ==========
        ready : out std_logic            -- 就绪信号，表示控制单元处于空闲状态，可接受新命令
    );
end entity multi_input_cu;

-- ============================================================================
-- 架构名称: behavior
-- 功能描述: 采用三段式状态机设计，包含状态转换逻辑、次态逻辑和输出逻辑
-- ============================================================================
architecture behavior of multi_input_cu is

    -- ========== 内部信号定义 ==========
    signal present_state : mi_states;    -- 当前状态寄存器，保存FSM的当前状态
    signal next_state : mi_states;       -- 次态信号，由组合逻辑计算出的下一个状态

begin

    -- ========================================================================
    -- 进程名称: state_transition (状态转换进程)
    -- 类型: 时序逻辑（同步复位）
    -- 功能描述: 实现状态机的状态寄存器，在时钟上升沿更新当前状态
    -- 敏感信号: clk (时钟), rst_n (异步复位)
    -- 说明: 
    --   1. 当复位信号rst_n为低电平时，异步复位到reset状态
    --   2. 在时钟上升沿，将次态next_state同步到当前状态present_state
    --   3. 这是典型的Mealy/Moore状态机的状态寄存器实现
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
    -- 功能描述: 根据当前状态和输入信号，计算状态机的下一个状态
    -- 敏感信号: present_state, restart, start, neurons_ready, exc_yes, 
    --          exc_stop, inh_yes, inh_stop
    -- 状态机说明:
    --   本状态机控制神经元输入处理的完整流程，包括以下几个阶段：
    --   1. 复位和初始化阶段 (reset -> idle_wait -> idle)
    --   2. 脉冲采样阶段 (sample)
    --   3. 输入更新阶段：
    --      - 仅兴奋性输入: exc_wait -> exc_update -> idle
    --      - 仅抑制性输入: inh_wait -> inh_update -> idle
    --      - 同时有两种输入: exc_inh_wait -> exc_update_full -> 
    --                        inh_wait_full -> inh_update_full -> idle
    -- ========================================================================
    state_evaluation : process(present_state, restart, start, neurons_ready, exc_yes, exc_stop, inh_yes, inh_stop )
    begin

        case present_state is

            -- ================================================================
            -- 状态: reset (复位状态)
            -- 功能: 系统初始化的起始状态
            -- 转换条件: 无条件跳转到idle_wait状态
            -- 说明: 此状态仅在复位后的第一个时钟周期出现
            -- ================================================================
            when reset =>
                next_state <= idle_wait;


            -- ================================================================
            -- 状态: idle_wait (空闲等待状态)
            -- 功能: 等待神经元完成初始化并就绪
            -- 转换条件:
            --   - neurons_ready = 1: 神经元就绪，跳转到idle状态
            --   - neurons_ready = 0: 继续等待，保持在当前状态
            -- 说明: 这是上电后或重启后必经的等待阶段
            -- ================================================================
            when idle_wait =>
                if neurons_ready = '1' 
                then
                    next_state <= idle;
                else
                    next_state <= idle_wait;
                end if;

            -- ================================================================
            -- 状态: idle (空闲状态)
            -- 功能: 系统就绪，等待控制命令
            -- 转换条件:
            --   - restart = 1: 收到重启命令，跳转到init_wait进行重新初始化
            --   - restart = 0 且 start = 1: 收到启动命令，跳转到sample进行脉冲采样
            --   - restart = 0 且 start = 0: 保持空闲状态
            -- 说明: 这是系统的主要待机状态，ready信号在此状态下为高电平
            -- ================================================================
            when idle =>
                if restart = '1' 
                then
                    next_state <= init_wait;
                else
                    if start = '1' 
                    then
                        next_state <= sample;
                    else
                        next_state <= idle;
                    end if;
                end if;


            -- ================================================================
            -- 状态: init_wait (初始化等待状态)
            -- 功能: 等待神经元完成重启初始化
            -- 转换条件:
            --   - neurons_ready = 1: 神经元重启完成，跳转到init状态
            --   - neurons_ready = 0: 继续等待，保持在当前状态
            -- 说明: 在收到restart命令后进入此状态
            -- ================================================================
            when init_wait =>
                if neurons_ready = '1' 
                then
                    next_state <= init;
                else
                    next_state <= init_wait;
                end if;

            -- ================================================================
            -- 状态: init (初始化状态)
            -- 功能: 发出神经元重启信号
            -- 转换条件: 无条件跳转到idle状态
            -- 说明: 在此状态下，neuron_restart信号被置为高电平一个时钟周期
            -- ================================================================
            when init =>
                next_state <= idle;

            -- ================================================================
            -- 状态: sample (脉冲采样状态)
            -- 功能: 采样输入脉冲并根据采样结果决定后续处理流程
            -- 转换条件: 根据exc_yes和inh_yes的组合决定下一状态
            --   - exc_yes=1 且 inh_yes=1: 同时有兴奋性和抑制性输入，
            --                             跳转到exc_inh_wait (完整处理流程)
            --   - exc_yes=1 且 inh_yes=0: 仅有兴奋性输入，跳转到exc_wait
            --   - exc_yes=0 且 inh_yes=1: 仅有抑制性输入，跳转到inh_wait
            --   - exc_yes=0 且 inh_yes=0: 无输入需要处理，直接返回idle
            -- 说明: 在此状态下，spike_sample信号被置为高电平，触发脉冲采样
            --       exc和inh信号也被置为高电平，用于锁存采样结果
            -- ================================================================
            when sample =>
                if exc_yes = '1' 
                then
                    if inh_yes = '1' 
                    then
                        next_state <= exc_inh_wait;
                    else
                        next_state <= exc_wait;
                    end if;
                else
                    if inh_yes = '1' 
                    then
                        next_state <= inh_wait;
                    else
                        next_state <= idle;
                    end if;
                end if;


            -- ================================================================
            -- 状态: exc_inh_wait (兴奋-抑制等待状态)
            -- 功能: 等待神经元准备好接收兴奋性输入更新（完整处理流程）
            -- 转换条件:
            --   - neurons_ready = 1: 神经元就绪，跳转到exc_update_full
            --   - neurons_ready = 0: 继续等待，保持在当前状态
            -- 说明: 这是同时存在兴奋性和抑制性输入时的等待阶段，
            --       将先处理兴奋性输入，再处理抑制性输入
            -- ================================================================
            when exc_inh_wait =>
                if neurons_ready = '1' 
                then
                    next_state <= exc_update_full;
                else
                    next_state <= exc_inh_wait;
                end if;

            -- ================================================================
            -- 状态: exc_update_full (兴奋性完整更新状态)
            -- 功能: 遍历所有兴奋性输入，逐个更新神经元权重
            -- 转换条件:
            --   - exc_stop = 1: 所有兴奋性输入处理完毕，跳转到inh_wait_full
            --   - exc_stop = 0: 继续处理，保持在当前状态
            -- 说明: 在此状态下，exc信号保持高电平，exc_cnt_en使能兴奋性计数器
            --       计数器每次递增指向下一个兴奋性输入，直到所有输入处理完毕
            -- ================================================================
            when exc_update_full =>
                if exc_stop = '1' 
                then
                    next_state <= inh_wait_full;
                else
                    next_state <= exc_update_full;
                end if;

            -- ================================================================
            -- 状态: inh_wait_full (抑制性完整等待状态)
            -- 功能: 等待神经元准备好接收抑制性输入更新（完整处理流程）
            -- 转换条件:
            --   - neurons_ready = 1: 神经元就绪，跳转到inh_update_full
            --   - neurons_ready = 0: 继续等待，保持在当前状态
            -- 说明: 兴奋性输入处理完成后，开始准备处理抑制性输入
            -- ================================================================
            when inh_wait_full =>
                if neurons_ready = '1' 
                then
                    next_state <= inh_update_full;
                else
                    next_state <= inh_wait_full;
                end if;

            -- ================================================================
            -- 状态: inh_update_full (抑制性完整更新状态)
            -- 功能: 遍历所有抑制性输入，逐个更新神经元权重
            -- 转换条件:
            --   - inh_stop = 1: 所有抑制性输入处理完毕，返回idle状态
            --   - inh_stop = 0: 继续处理，保持在当前状态
            -- 说明: 在此状态下，inh信号保持高电平，inh_cnt_en使能抑制性计数器
            --       计数器每次递增指向下一个抑制性输入，直到所有输入处理完毕
            --       完成后整个输入处理流程结束，返回空闲状态
            -- ================================================================
            when inh_update_full =>
                if inh_stop = '1' 
                then
                    next_state <= idle;
                else
                    next_state <= inh_update_full;
                end if;


            -- ================================================================
            -- 状态: exc_wait (兴奋性等待状态)
            -- 功能: 等待神经元准备好接收兴奋性输入更新（仅兴奋性输入）
            -- 转换条件:
            --   - neurons_ready = 1: 神经元就绪，跳转到exc_update
            --   - neurons_ready = 0: 继续等待，保持在当前状态
            -- 说明: 这是仅存在兴奋性输入（无抑制性输入）时的等待阶段
            -- ================================================================
            when exc_wait =>
                if neurons_ready = '1' 
                then
                    next_state <= exc_update;
                else
                    next_state <= exc_wait;
                end if;

            -- ================================================================
            -- 状态: exc_update (兴奋性更新状态)
            -- 功能: 遍历所有兴奋性输入，逐个更新神经元权重（仅兴奋性输入）
            -- 转换条件:
            --   - exc_stop = 1: 所有兴奋性输入处理完毕，返回idle状态
            --   - exc_stop = 0: 继续处理，保持在当前状态
            -- 说明: 与exc_update_full类似，但处理完成后直接返回idle，
            --       无需再处理抑制性输入
            -- ================================================================
            when exc_update =>
                if exc_stop = '1' 
                then
                    next_state <= idle;
                else
                    next_state <= exc_update;
                end if;

            -- ================================================================
            -- 状态: inh_wait (抑制性等待状态)
            -- 功能: 等待神经元准备好接收抑制性输入更新（仅抑制性输入）
            -- 转换条件:
            --   - neurons_ready = 1: 神经元就绪，跳转到inh_update
            --   - neurons_ready = 0: 继续等待，保持在当前状态
            -- 说明: 这是仅存在抑制性输入（无兴奋性输入）时的等待阶段
            -- ================================================================
            when inh_wait =>
                if neurons_ready = '1' 
                then
                    next_state <= inh_update;
                else
                    next_state <= inh_wait;
                end if;

            -- ================================================================
            -- 状态: inh_update (抑制性更新状态)
            -- 功能: 遍历所有抑制性输入，逐个更新神经元权重（仅抑制性输入）
            -- 转换条件:
            --   - inh_stop = 1: 所有抑制性输入处理完毕，返回idle状态
            --   - inh_stop = 0: 继续处理，保持在当前状态
            -- 说明: 与inh_update_full类似，但这是在没有兴奋性输入时使用
            -- ================================================================
            when inh_update =>
                if inh_stop = '1' 
                then
                    next_state <= idle;
                else
                    next_state <= inh_update;
                end if;

            -- ================================================================
            -- 状态: others (非法状态)
            -- 功能: 容错处理，捕获所有未定义的状态
            -- 转换条件: 无条件跳转到reset状态
            -- 说明: 这是安全机制，防止状态机进入未定义状态导致系统失控
            -- ================================================================
            when others =>
                next_state <= reset;


        end case;

    end process state_evaluation;

    -- ========================================================================
    -- 进程名称: output_evaluation (输出评估进程)
    -- 类型: 组合逻辑 (Mealy状态机输出)
    -- 功能描述: 根据当前状态，生成相应的控制输出信号
    -- 敏感信号: present_state
    -- 设计方法: 采用默认值 + 特殊状态覆盖的方式，避免产生锁存器
    -- 输出信号分类:
    --   1. 计数器控制: exc_cnt_en, exc_cnt_rst_n, inh_cnt_en, inh_cnt_rst_n
    --   2. 输入类型指示: exc, inh
    --   3. 脉冲控制: spike_sample, spike_rst_n
    --   4. 系统控制: neuron_restart, ready
    -- ========================================================================
    output_evaluation : process(present_state )
    begin
        -- ====================================================================
        -- 默认输出值设置
        -- 说明: 先将所有输出设置为默认（非激活）状态，然后在case语句中
        --       根据具体状态覆盖需要激活的信号。这种方法确保组合逻辑完备，
        --       避免产生意外的锁存器（latch）。
        -- ====================================================================
        exc_cnt_en <= '0';          -- 默认禁止兴奋性计数器
        exc_cnt_rst_n <= '0';       -- 默认复位兴奋性计数器（低有效）
        inh_cnt_en <= '0';          -- 默认禁止抑制性计数器
        inh_cnt_rst_n <= '0';       -- 默认复位抑制性计数器（低有效）
        exc <= '0';                 -- 默认无兴奋性输入处理
        inh <= '0';                 -- 默认无抑制性输入处理
        spike_sample <= '0';        -- 默认不进行脉冲采样
        spike_rst_n <= '1';         -- 默认不复位脉冲缓冲（高有效不复位）
        neuron_restart <= '0';      -- 默认不重启神经元
        ready <= '0';               -- 默认系统未就绪

        case present_state is

            -- ================================================================
            -- 状态输出: reset
            -- 功能: 复位所有计数器和脉冲缓冲器
            -- 输出信号:
            --   - exc_cnt_rst_n = 0: 复位兴奋性计数器
            --   - inh_cnt_rst_n = 0: 复位抑制性计数器
            --   - spike_rst_n = 0: 复位脉冲缓冲器
            -- ================================================================
            when reset =>
                exc_cnt_rst_n <= '0';
                inh_cnt_rst_n <= '0';
                spike_rst_n <= '0';


            -- ================================================================
            -- 状态输出: idle_wait
            -- 功能: 等待神经元就绪，系统未准备好接受命令
            -- 输出信号:
            --   - ready = 0: 系统未就绪（显式设置，虽然默认值已为0）
            -- ================================================================
            when idle_wait =>
                ready <= '0';

            -- ================================================================
            -- 状态输出: idle
            -- 功能: 系统空闲就绪，可以接受新命令；复位脉冲缓冲器
            -- 输出信号:
            --   - ready = 1: 系统就绪，可接受start或restart命令
            --   - spike_rst_n = 0: 复位脉冲缓冲器，清空上一轮的脉冲数据
            -- 说明: 这是用户可以发送命令的唯一状态
            -- ================================================================
            when idle =>
                ready <= '1';
                spike_rst_n <= '0';

            -- ================================================================
            -- 状态输出: init_wait
            -- 功能: 等待神经元初始化完成，系统未就绪
            -- 输出信号:
            --   - ready = 0: 系统未就绪
            -- ================================================================
            when init_wait =>
                ready <= '0';

            -- ================================================================
            -- 状态输出: init
            -- 功能: 发出神经元重启命令
            -- 输出信号:
            --   - neuron_restart = 1: 触发所有神经元重新初始化
            -- 说明: 此信号仅在init状态保持一个时钟周期
            -- ================================================================
            when init =>
                neuron_restart <= '1';

            -- ================================================================
            -- 状态输出: sample
            -- 功能: 采样输入脉冲，锁存兴奋性和抑制性输入状态
            -- 输出信号:
            --   - exc = 1: 使能兴奋性输入通道，锁存兴奋性脉冲
            --   - inh = 1: 使能抑制性输入通道，锁存抑制性脉冲
            --   - spike_sample = 1: 触发脉冲采样操作
            --   - ready = 0: 系统正在工作，不接受新命令
            -- 说明: 在此状态下同时采样两种类型的输入，然后根据采样结果
            --       （exc_yes和inh_yes）决定后续处理流程
            -- ================================================================
            when sample =>
                exc <= '1';
                inh <= '1';
                spike_sample <= '1';
                ready <= '0';


            -- ================================================================
            -- 状态输出: exc_inh_wait
            -- 功能: 等待神经元准备好处理兴奋性输入
            -- 输出信号:
            --   - ready = 0: 系统正在工作
            -- ================================================================
            when exc_inh_wait =>
                ready <= '0';

            -- ================================================================
            -- 状态输出: exc_update_full
            -- 功能: 更新兴奋性输入（完整处理流程）
            -- 输出信号:
            --   - exc = 1: 指示当前正在处理兴奋性输入
            --   - exc_cnt_rst_n = 1: 释放兴奋性计数器复位（允许计数）
            --   - exc_cnt_en = 1: 使能兴奋性计数器，每个时钟周期递增
            -- 说明: 计数器从0开始递增，每个计数值对应一个兴奋性输入神经元
            --       的地址或索引，用于遍历所有兴奋性输入
            -- ================================================================
            when exc_update_full =>
                exc <= '1';
                exc_cnt_rst_n <= '1';
                exc_cnt_en <= '1';

            -- ================================================================
            -- 状态输出: inh_wait_full
            -- 功能: 等待神经元准备好处理抑制性输入
            -- 输出信号:
            --   - ready = 0: 系统正在工作
            -- ================================================================
            when inh_wait_full =>
                ready <= '0';

            -- ================================================================
            -- 状态输出: inh_update_full
            -- 功能: 更新抑制性输入（完整处理流程）
            -- 输出信号:
            --   - inh = 1: 指示当前正在处理抑制性输入
            --   - inh_cnt_en = 1: 使能抑制性计数器，每个时钟周期递增
            --   - inh_cnt_rst_n = 1: 释放抑制性计数器复位（允许计数）
            -- 说明: 与exc_update_full类似，用于遍历所有抑制性输入
            -- ================================================================
            when inh_update_full =>
                inh <= '1';
                inh_cnt_en <= '1';
                inh_cnt_rst_n <= '1';

            -- ================================================================
            -- 状态输出: exc_wait
            -- 功能: 等待神经元准备好处理兴奋性输入（仅兴奋性流程）
            -- 输出信号:
            --   - ready = 0: 系统正在工作
            -- ================================================================
            when exc_wait =>
                ready <= '0';

            -- ================================================================
            -- 状态输出: exc_update
            -- 功能: 更新兴奋性输入（仅兴奋性流程）
            -- 输出信号:
            --   - exc = 1: 指示当前正在处理兴奋性输入
            --   - exc_cnt_rst_n = 1: 释放兴奋性计数器复位
            --   - exc_cnt_en = 1: 使能兴奋性计数器
            -- 说明: 与exc_update_full功能相同，但用于仅有兴奋性输入的场景
            -- ================================================================
            when exc_update =>
                exc <= '1';
                exc_cnt_rst_n <= '1';
                exc_cnt_en <= '1';

            -- ================================================================
            -- 状态输出: inh_wait
            -- 功能: 等待神经元准备好处理抑制性输入（仅抑制性流程）
            -- 输出信号:
            --   - ready = 0: 系统正在工作
            -- ================================================================
            when inh_wait =>
                ready <= '0';

            -- ================================================================
            -- 状态输出: inh_update
            -- 功能: 更新抑制性输入（仅抑制性流程）
            -- 输出信号:
            --   - inh = 1: 指示当前正在处理抑制性输入
            --   - inh_cnt_en = 1: 使能抑制性计数器
            --   - inh_cnt_rst_n = 1: 释放抑制性计数器复位
            -- 说明: 与inh_update_full功能相同，但用于仅有抑制性输入的场景
            -- ================================================================
            when inh_update =>
                inh <= '1';
                inh_cnt_en <= '1';
                inh_cnt_rst_n <= '1';

            -- ================================================================
            -- 状态输出: others
            -- 功能: 非法状态的安全输出
            -- 输出信号:
            --   - spike_rst_n = 0: 复位脉冲缓冲器
            -- 说明: 在非法状态下，复位脉冲缓冲以防止错误数据传播
            -- ================================================================
            when others =>
                spike_rst_n <= '0';


        end case;

    end process output_evaluation;

    -- ========================================================================
    -- 架构结束
    -- 说明: 本架构实现了一个完整的三段式有限状态机，用于控制神经元网络
    --       的多输入处理流程。状态机协调了脉冲采样、输入分类、权重更新等
    --       操作的时序关系，确保神经元按正确的顺序处理兴奋性和抑制性输入。
    -- ========================================================================

end architecture behavior;

