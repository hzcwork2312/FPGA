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
use work.spiker_pkg.all;                    -- 包含neuron_states类型定义

-------------------------------------------------------------------------------
-- 实体名称: neuron_cu_subtractive
-- 功能描述: LIF神经元控制单元（Control Unit）- 状态机
--
-- 状态机类型：Moore型有限状态机（输出只依赖于当前状态）
--
-- 状态定义（来自spiker_pkg）：
--   - reset: 复位状态
--   - idle: 空闲状态，等待输入
--   - init: 初始化状态，重置膜电位
--   - excite: 兴奋状态，V = V + W_exc
--   - inhibit: 抑制状态，V = V + W_inh（W_inh是负值）
--   - leak: 泄漏状态，V = V - V/16
--   - fire: 发放状态，V = V - V_th，输出脉冲
--
-- 工作原理：
--   根据输入信号（exc, inh, exceed_v_th）决定进入哪个状态
--   每个状态输出不同的控制信号给数据通路
-------------------------------------------------------------------------------
entity neuron_cu_subtractive is
    port (
        -- ========== 输入控制信号 ==========
        clk         : in std_logic;      -- 时钟
        rst_n       : in std_logic;      -- 复位
        restart     : in std_logic;      -- 重启（新时间步开始）
        
        -- ========== 输入状态信号 ==========
        exc         : in std_logic;      -- 有兴奋输入需要处理
        inh         : in std_logic;      -- 有抑制输入需要处理
        exceed_v_th : in std_logic;      -- 膜电位超过阈值（来自DP）
        
        -- ========== 输出控制信号（给DP） ==========
        update_sel   : out std_logic_vector(1 downto 0);  -- 选择更新源
        add_or_sub   : out std_logic;    -- 加减控制
        v_en         : out std_logic;    -- V寄存器使能
        v_rst_n      : out std_logic;    -- V寄存器复位
        
        -- ========== 输出状态信号 ==========
        neuron_ready : out std_logic;    -- 神经元就绪标志
        out_spike    : out std_logic     -- 输出脉冲
    );
end entity neuron_cu_subtractive;

architecture behavior of neuron_cu_subtractive is

    -------------------------------------------------------------------------------
    -- 内部信号：状态寄存器
    -------------------------------------------------------------------------------
    signal present_state : neuron_states;    -- 当前状态
    signal next_state    : neuron_states;    -- 下一状态

begin

    -------------------------------------------------------------------------------
    -- 进程1：状态转换（同步时序逻辑）
    -- 功能：在时钟上升沿更新状态
    -------------------------------------------------------------------------------
    state_transition : process(clk, rst_n)
    begin
        if rst_n = '0' then                  -- 异步复位
            present_state <= reset;
            
        elsif(clk'event and clk = '1') then  -- 时钟上升沿
            present_state <= next_state;     -- 状态更新
        end if;
    end process state_transition;

    -------------------------------------------------------------------------------
    -- 进程2：次态逻辑（组合逻辑）
    -- 功能：根据当前状态和输入，决定下一个状态
    -------------------------------------------------------------------------------
    state_evaluation : process(present_state, restart, exc, inh, exceed_v_th)
    begin
        case present_state is
            
            -- 复位状态：初始化后进入空闲
            when reset =>
                next_state <= idle;

            
            -- 空闲状态：等待输入或重启信号
            when idle =>
                if restart = '1' then           -- 新时间步开始
                    next_state <= init;         -- 进入初始化
                else
                    if exc = '1' then           -- 有兴奋输入
                        if inh = '1' then       -- 同时有抑制输入
                            if exceed_v_th = '1' then  -- 且V已超过阈值
                                next_state <= fire;     -- 发放脉冲
                            else
                                next_state <= leak;     -- 执行泄漏
                            end if;
                        else                    -- 只有兴奋输入
                            next_state <= excite;       -- 执行兴奋
                        end if;
                    else
                        if inh = '1' then       -- 只有抑制输入
                            next_state <= inhibit;      -- 执行抑制
                        else                    -- 无输入
                            next_state <= idle;         -- 保持空闲
                        end if;
                    end if;
                end if;

            -- 初始化状态：将膜电位复位为0
            when init =>
                next_state <= idle;

            
            -- 发放状态：输出脉冲，V = V - V_th
            when fire =>
                if exc = '1' and inh = '1' then   -- 还有输入需要处理
                    next_state <= leak;           -- 继续泄漏
                else
                    next_state <= idle;           -- 返回空闲
                end if;

            -- 泄漏状态：V = V - V/16（膜电位衰减）
            when leak =>
                if exc = '1' and inh = '1' then   -- 还有输入持续
                    next_state <= leak;           -- 继续泄漏
                else
                    next_state <= idle;           -- 返回空闲
                end if;

            -- 兴奋状态：V = V + W_exc（增加膜电位）
            when excite =>
                if exc = '1' then                 -- 还有兴奋输入
                    next_state <= excite;         -- 继续累加
                else
                    next_state <= idle;           -- 返回空闲
                end if;

            -- 抑制状态：V = V + W_inh（减少膜电位，因为W_inh是负值）
            when inhibit =>
                if inh = '1' then                 -- 还有抑制输入
                    next_state <= inhibit;        -- 继续抑制
                else
                    next_state <= idle;           -- 返回空闲
                end if;

            -- 异常状态：返回复位
            when others =>
                next_state <= reset;

        end case;
    end process state_evaluation;

    -------------------------------------------------------------------------------
    -- 进程3：输出逻辑（组合逻辑）
    -- 功能：根据当前状态，产生相应的控制信号
    -------------------------------------------------------------------------------
    output_evaluation : process(present_state)
    begin
        -- 默认输出值（避免latch）
        update_sel   <= "01";    -- 默认选择泄漏项
        add_or_sub   <= '0';     -- 默认加法
        v_en         <= '0';     -- 默认不更新
        v_rst_n      <= '1';     -- 默认不复位
        out_spike    <= '0';     -- 默认不发放
        neuron_ready <= '0';     -- 默认未就绪

        case present_state is

            -- 复位状态：清零膜电位
            when reset =>
                v_rst_n <= '0';              -- 复位V=0

            -- 空闲状态：等待输入
            when idle =>
                neuron_ready <= '1';         -- 标记就绪

            -- 初始化状态：重置膜电位（新时间步开始）
            when init =>
                v_rst_n <= '0';              -- 复位V=0

            -- 兴奋状态：V = V + W_exc
            when excite =>
                update_sel <= "10";          -- 选择兴奋权重
                v_en       <= '1';           -- 使能V更新
                                            -- add_or_sub='0'：执行加法

            -- 抑制状态：V = V + W_inh
            when inhibit =>
                update_sel <= "11";          -- 选择抑制权重
                v_en       <= '1';           -- 使能V更新
                                            -- add_or_sub='0'：执行加法（W_inh本身是负值）

            -- 泄漏状态：V = V - V/16
            when leak =>
                update_sel <= "01";          -- 选择V_shifted（V>>4）
                v_en       <= '1';           -- 使能V更新
                add_or_sub <= '1';           -- 执行减法

            -- 发放状态：V = V - V_th，输出脉冲
            when fire =>
                update_sel <= "00";          -- 选择阈值V_th
                add_or_sub <= '1';           -- 执行减法
                v_en       <= '1';           -- 使能V更新
                out_spike  <= '1';           -- 输出脉冲！

            -- 异常状态
            when others =>
                v_rst_n <= '0';              -- 复位

        end case;
    end process output_evaluation;

-------------------------------------------------------------------------------
-- 架构结束
--
-- 状态转换示例：
--   初始：idle
--   收到restart → init → idle（V被清零）
--   收到exc=1 → excite（V增加）→ idle
--   收到exc=1, inh=1, V<V_th → leak（V衰减）→ idle
--   收到exc=1, inh=1, V>V_th → fire（发放脉冲，V减阈值）→ idle
-------------------------------------------------------------------------------
end architecture behavior;

