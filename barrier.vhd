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
-- 引入工作库中的spiker包
library work;
use work.spiker_pkg.all;

-- ============================================================================
-- 实体名称: barrier (同步屏障)
-- 功能描述: 实现神经网络中的同步屏障功能，用于在指定时刻采样和锁存数据。
--          典型应用场景是在神经网络层间同步数据传递，确保所有神经元的
--          输出在同一时刻被采样并传递到下一层。
-- 
-- 设计架构: 控制单元 + 数据通路（CU + DP）
--   - 控制单元(barrier_cu): 实现状态机控制逻辑
--   - 数据通路(reg_sync_rst): 实现数据存储寄存器
-- 
-- 工作原理:
--   1. 初始化: restart信号复位寄存器，清除旧数据
--   2. 采样: out_sample信号触发，在时钟上升沿锁存reg_in到reg_out
--   3. 保持: 锁存的数据保持稳定，直到下一次采样或复位
-- 
-- 参数化设计: 通过泛型参数N配置数据位宽，支持任意宽度的数据总线
-- ============================================================================
entity barrier is
    generic (
        N : integer := 10            -- 数据位宽，默认10位，可根据神经元数量配置
    );
    port (
        -- ========== 时钟和复位信号 ==========
        clk : in std_logic;          -- 系统时钟信号
        rst_n : in std_logic;        -- 异步低有效复位信号
        
        -- ========== 控制输入信号 ==========
        restart : in std_logic;      -- 重启信号，触发寄存器清零
        out_sample : in std_logic;   -- 输出采样信号，触发数据锁存
        
        -- ========== 数据信号 ==========
        reg_in : in std_logic_vector(N-1 downto 0);   -- 输入数据总线（待采样数据）
        reg_out : out std_logic_vector(N-1 downto 0); -- 输出数据总线（已锁存数据）
        
        -- ========== 状态输出信号 ==========
        ready : out std_logic        -- 就绪信号，表示屏障空闲，可接受新命令
    );
end entity barrier;

-- ============================================================================
-- 架构名称: behavior
-- 功能描述: 采用控制单元与数据通路分离的经典设计模式（CU + DP）
-- 设计模式: 结构化设计，通过组件例化实现模块化
-- ============================================================================
architecture behavior of barrier is

    -- ========================================================================
    -- 组件声明: barrier_cu (屏障控制单元)
    -- 功能: 实现状态机控制逻辑，生成寄存器的控制信号
    -- ========================================================================
    component barrier_cu is
        port (
            clk : in std_logic;              -- 系统时钟
            rst_n : in std_logic;            -- 系统复位
            restart : in std_logic;          -- 重启命令
            out_sample : in std_logic;       -- 采样命令
            barrier_rst_n : out std_logic;   -- 寄存器复位控制信号
            barrier_en : out std_logic;      -- 寄存器使能控制信号
            ready : out std_logic            -- 就绪状态信号
        );
    end component;

    -- ========================================================================
    -- 组件声明: reg_sync_rst (同步复位寄存器)
    -- 功能: 实现可复位、可使能的并行寄存器，用于数据锁存
    -- 参数: N位宽，可配置
    -- ========================================================================
    component reg_sync_rst is
        generic (
            N : integer := 10                -- 寄存器位宽
        );
        port (
            clk : in std_logic;              -- 时钟信号
            en : in std_logic;               -- 使能信号（高电平锁存数据）
            rst_n : in std_logic;            -- 复位信号（低有效）
            reg_in : in std_logic_vector(N-1 downto 0);   -- 输入数据
            reg_out : out std_logic_vector(N-1 downto 0)  -- 输出数据
        );
    end component;

    -- ========================================================================
    -- 内部信号定义
    -- 说明: 这些信号未使用，可能是代码生成工具的遗留，可以安全移除
    -- ========================================================================
    signal present_state : mi_states;    -- 未使用的状态信号（控制单元内部已有）
    signal next_state : mi_states;       -- 未使用的状态信号（控制单元内部已有）
    
    -- ========================================================================
    -- 控制信号定义
    -- 说明: 连接控制单元和数据通路的内部控制信号
    -- ========================================================================
    signal barrier_rst_n : std_logic;    -- 内部复位控制信号（CU -> DP）
    signal barrier_en : std_logic;       -- 内部使能控制信号（CU -> DP）

begin

    -- ========================================================================
    -- 组件例化: control_unit (控制单元)
    -- 功能: 实例化 barrier_cu 控制单元
    -- 说明: 
    --   控制单元接收外部的restart和out_sample命令，经过状态机处理后，
    --   生成内部控制信号barrier_rst_n和barrier_en，用于控制数据通路的
    --   复位和数据锁存操作。同时输出ready信号指示系统状态。
    -- 
    -- 端口连接说明:
    --   输入: clk, rst_n (系统信号), restart, out_sample (命令信号)
    --   输出: barrier_rst_n, barrier_en (内部控制信号), ready (状态信号)
    -- ========================================================================
    control_unit : barrier_cu
        port map(
            clk => clk,                      -- 连接系统时钟
            rst_n => rst_n,                  -- 连接系统复位
            restart => restart,              -- 连接重启命令
            out_sample => out_sample,        -- 连接采样命令
            barrier_rst_n => barrier_rst_n,  -- 输出到数据通路的复位控制
            barrier_en => barrier_en,        -- 输出到数据通路的使能控制
            ready => ready                   -- 输出到外部的就绪信号
        );

    -- ========================================================================
    -- 组件例化: datapath (数据通路)
    -- 功能: 实例化 reg_sync_rst 寄存器
    -- 说明: 
    --   数据通路实现N位并行寄存器，受控制单元的控制信号驱动：
    --   - 当barrier_rst_n=0时，寄存器复位为全0
    --   - 当barrier_en=1时，在时钟上升沿锁存reg_in到reg_out
    --   - 锁存的数据保持稳定，直到下一次更新
    -- 
    -- 参数配置:
    --   N: 继承顶层实体的泛型参数，配置寄存器位宽
    -- 
    -- 端口连接说明:
    --   输入: clk (时钟), barrier_en (使能), barrier_rst_n (复位), 
    --         reg_in (输入数据)
    --   输出: reg_out (输出数据)
    -- 
    -- 工作时序:
    --   T0: barrier_rst_n=0 --> reg_out 复位为 0x000...
    --   T1: barrier_en=1, reg_in=0xXXX --> reg_out 在时钟上升沿变为 0xXXX
    --   T2: barrier_en=0 --> reg_out 保持 0xXXX 不变
    -- ========================================================================
    datapath : reg_sync_rst
        generic map(
            N => N                           -- 配置寄存器位宽
        )
        port map(
            clk => clk,                      -- 连接系统时钟
            en => barrier_en,                -- 连接控制单元的使能信号
            rst_n => barrier_rst_n,          -- 连接控制单元的复位信号
            reg_in => reg_in,                -- 连接外部输入数据
            reg_out => reg_out               -- 连接外部输出数据
        );

    -- ========================================================================
    -- 架构结束
    -- 
    -- 模块总结:
    --   本模块实现了一个参数化的同步屏障，采用经典的控制单元与数据通路
    --   分离设计。控制单元负责命令解析和时序控制，数据通路负责数据存储。
    --   
    -- 信号流向:
    --   外部命令 --> 控制单元(状态机) --> 内部控制信号 --> 数据通路(寄存器)
    --   外部数据 --> 数据通路 --> 外部输出
    -- 
    -- 应用场景:
    --   在神经网络推理中，本模块用于在特定时刻采样神经元层的输出，
    --   并将采样结果稳定保持，供下一层神经元读取。这确保了层间数据
    --   传递的同步性，避免了数据竞争和时序违例。
    -- 
    -- 性能特点:
    --   - 采样延迟: 1个时钟周期（从out_sample到数据锁存）
    --   - 复位延迟: 1个时钟周期（从restart到寄存器清零）
    --   - 数据保持: 稳定保持直到下一次更新
    -- ========================================================================

end architecture behavior;

