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
-- 实体名称: barrier_cu (屏障控制单元)
-- 功能描述: 控制同步屏障寄存器的操作，包括复位和数据采样/锁存功能。
--          用于在神经网络推理过程中，在特定时刻采样神经元的输出状态。
-- 应用场景: 神经网络层间数据传递的同步控制
-- ============================================================================
entity barrier_cu is
    port (
        -- ========== 时钟和复位信号 ==========
        clk : in std_logic;              -- 系统时钟信号
        rst_n : in std_logic;            -- 异步低有效复位信号
        
        -- ========== 控制输入信号 ==========
        restart : in std_logic;          -- 重启信号，触发屏障寄存器复位
        out_sample : in std_logic;       -- 输出采样信号，触发数据锁存操作
        
        -- ========== 控制输出信号 ==========
        barrier_rst_n : out std_logic;   -- 屏障寄存器复位信号（低有效）
        barrier_en : out std_logic;      -- 屏障寄存器使能信号，控制数据锁存
        ready : out std_logic            -- 就绪信号，表示控制单元空闲，可接受新命令
    );
end entity barrier_cu;

-- ============================================================================
-- 架构名称: behavior
-- 功能描述: 采用三段式状态机设计，实现简单的屏障控制逻辑
-- 状态数量: 4个（reset, idle, init, sample）
-- ============================================================================
architecture behavior of barrier_cu is

    -- ========== 内部信号定义 ==========
    signal present_state : mi_states;    -- 当前状态寄存器，保存FSM的当前状态
    signal next_state : mi_states;       -- 次态信号，由组合逻辑计算出的下一个状态

begin

    -- ========================================================================
    -- 进程名称: state_transition (状态转换进程)
    -- 类型: 时序逻辑（异步复位）
    -- 功能描述: 实现状态机的状态寄存器，在时钟上升沿更新当前状态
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
    -- 功能描述: 根据当前状态和输入信号，计算状态机的下一个状态
    -- 敏感信号: present_state, restart, out_sample
    -- 状态机说明:
    --   本状态机实现简单的控制流程：
    --   1. 复位流程: reset -> idle
    --   2. 初始化流程: idle -> init -> idle (当restart=1时)
    --   3. 采样流程: idle -> sample -> idle (当out_sample=1时)
    --   
    --   状态转换图:
    --   reset --> idle <--> init
    --              ^
    --              |
    --              v
    --           sample
    -- ========================================================================
    state_evaluation : process(present_state, restart, out_sample )
    begin

        case present_state is

            -- ================================================================
            -- 状态: reset (复位状态)
            -- 功能: 系统初始化的起始状态
            -- 转换条件: 无条件跳转到idle状态
            -- 说明: 此状态仅在复位后的第一个时钟周期出现
            -- ================================================================
            when reset =>
                next_state <= idle;

            -- ================================================================
            -- 状态: idle (空闲状态)
            -- 功能: 系统就绪，等待控制命令
            -- 转换条件:
            --   - restart = 1: 收到重启命令，跳转到init状态进行寄存器复位
            --   - restart = 0 且 out_sample = 1: 收到采样命令，跳转到sample状态
            --   - restart = 0 且 out_sample = 0: 保持空闲状态
            -- 说明: 这是系统的主要待机状态，ready信号在此状态下为高电平
            --       restart具有更高的优先级，会优先响应
            -- ================================================================
            when idle =>
                if restart = '1' 
                then
                    next_state <= init;
                else
                    if out_sample = '1' 
                    then
                        next_state <= sample;
                    else
                        next_state <= idle;
                    end if;
                end if;

            -- ================================================================
            -- 状态: init (初始化状态)
            -- 功能: 复位屏障寄存器，清除旧数据
            -- 转换条件: 无条件跳转到idle状态
            -- 说明: 在此状态下，barrier_rst_n信号被置为低电平一个时钟周期，
            --       触发寄存器复位操作
            -- ================================================================
            when init =>
                next_state <= idle;

            -- ================================================================
            -- 状态: sample (采样状态)
            -- 功能: 使能屏障寄存器，锁存输入数据
            -- 转换条件: 无条件跳转到idle状态
            -- 说明: 在此状态下，barrier_en信号被置为高电平一个时钟周期，
            --       寄存器在时钟上升沿锁存reg_in的数据到reg_out
            -- ================================================================
            when sample =>
                next_state <= idle;

            -- ================================================================
            -- 状态: others (非法状态)
            -- 功能: 容错处理，捕获所有未定义的状态
            -- 转换条件: 跳转到idle状态
            -- 说明: 安全机制，防止状态机进入未定义状态
            -- ================================================================
            when others =>
                next_state <= idle;


        end case;

    end process state_evaluation;

    -- ========================================================================
    -- 进程名称: output_evaluation (输出评估进程)
    -- 类型: 组合逻辑 (Moore状态机输出)
    -- 功能描述: 根据当前状态，生成相应的控制输出信号
    -- 敏感信号: present_state
    -- 设计方法: 采用默认值 + 特殊状态覆盖的方式，避免产生锁存器
    -- 输出信号说明:
    --   1. ready: 系统就绪标志（在idle和others状态为高电平）
    --   2. barrier_rst_n: 寄存器复位信号（低有效，在reset和init状态为低电平）
    --   3. barrier_en: 寄存器使能信号（在sample状态为高电平）
    -- ========================================================================
    output_evaluation : process(present_state )
    begin
        -- ====================================================================
        -- 默认输出值设置
        -- 说明: 先将所有输出设置为默认（非激活）状态，然后在case语句中
        --       根据具体状态覆盖需要激活的信号。这种方法确保组合逻辑完备。
        -- ====================================================================
        ready <= '0';               -- 默认系统未就绪
        barrier_rst_n <= '1';       -- 默认不复位寄存器（高电平表示不复位）
        barrier_en <= '0';          -- 默认禁止寄存器锁存数据

        case present_state is

            -- ================================================================
            -- 状态输出: reset
            -- 功能: 复位屏障寄存器
            -- 输出信号:
            --   - barrier_rst_n = 0: 复位寄存器，清零所有数据
            -- 说明: 系统上电复位时执行
            -- ================================================================
            when reset =>
                barrier_rst_n <= '0';

            -- ================================================================
            -- 状态输出: idle
            -- 功能: 系统空闲就绪，可以接受新命令
            -- 输出信号:
            --   - ready = 1: 系统就绪，可接受restart或out_sample命令
            -- 说明: 这是主要的待机状态，外部模块可以在此时发送控制命令
            -- ================================================================
            when idle =>
                ready <= '1';

            -- ================================================================
            -- 状态输出: init
            -- 功能: 执行寄存器复位操作
            -- 输出信号:
            --   - barrier_rst_n = 0: 复位寄存器
            -- 说明: 响应restart命令，清除寄存器中的旧数据
            -- ================================================================
            when init =>
                barrier_rst_n <= '0';

            -- ================================================================
            -- 状态输出: sample
            -- 功能: 执行数据采样/锁存操作
            -- 输出信号:
            --   - barrier_en = 1: 使能寄存器，在下一个时钟上升沿锁存输入数据
            -- 说明: 响应out_sample命令，将reg_in的数据锁存到reg_out
            --       这是屏障模块的核心功能，用于同步采样神经元输出
            -- ================================================================
            when sample =>
                barrier_en <= '1';

            -- ================================================================
            -- 状态输出: others
            -- 功能: 非法状态的安全输出
            -- 输出信号:
            --   - ready = 1: 声明系统就绪，允许恢复正常操作
            -- 说明: 容错设计，即使进入非法状态也能让外部模块感知并可能恢复
            -- ================================================================
            when others =>
                ready <= '1';

        end case;

    end process output_evaluation;

    -- ========================================================================
    -- 架构结束
    -- 说明: 本控制单元实现了一个简单而高效的屏障控制状态机，提供了
    --       复位和数据采样两个核心功能。设计简洁，状态转换清晰，
    --       所有操作都在一个时钟周期内完成，延迟最小。
    -- ========================================================================

end architecture behavior;

