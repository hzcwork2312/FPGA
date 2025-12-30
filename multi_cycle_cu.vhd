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
-- 引入工作库中的spiker包，包含状态机类型定义（mc_states）
library work;
use work.spiker_pkg.all;

-- ============================================================================
-- 实体名称: multi_cycle_cu (多周期/多时间步控制单元)
-- 功能描述: 脉冲神经网络的顶层时序控制器，管理网络在多个时间步上的迭代运行
-- 
-- 工作原理:
--   脉冲神经网络是时序系统，需要在多个时间步（time steps）上演化：
--   
--   时间步0: 输入第1帧数据 -> 网络处理 -> 输出脉冲
--   时间步1: 输入第2帧数据 -> 网络处理 -> 输出脉冲
--   时间步2: 输入第3帧数据 -> 网络处理 -> 输出脉冲
--   ...
--   时间步N: 输入第N帧数据 -> 网络处理 -> 输出脉冲
-- 
--   本控制器负责：
--   1. 初始化所有神经元层（发送restart信号）
--   2. 循环执行多个时间步（发送start_all信号）
--   3. 等待每个时间步所有层完成处理（监控all_ready信号）
--   4. 计数时间步数（控制cycles_cnt计数器）
--   5. 在达到指定时间步数后停止（响应stop信号）
-- 
-- 应用场景:
--   - 视频流处理: 每帧作为一个时间步
--   - 时序模式识别: 序列数据的逐步处理
--   - 动态系统仿真: 模拟神经元的时间演化
-- ============================================================================
entity multi_cycle_cu is
    port (
        -- ========== 时钟和复位信号 ==========
        clk : in std_logic;              -- 系统时钟信号
        rst_n : in std_logic;            -- 异步低有效复位信号
        
        -- ========== 控制输入信号 ==========
        start : in std_logic;            -- 启动信号，开始多时间步处理
        stop : in std_logic;             -- 停止信号，表示已达到目标时间步数
        
        -- ========== 状态反馈信号 ==========
        all_ready : in std_logic;        -- 所有神经元层就绪标志，表示当前时间步完成
        
        -- ========== 时间步计数器控制 ==========
        cycles_cnt_en : out std_logic;   -- 时间步计数器使能信号
        cycles_cnt_rst_n : out std_logic;-- 时间步计数器复位信号（低有效）
        
        -- ========== 控制输出信号 ==========
        ready : out std_logic;           -- 控制器就绪信号，表示可接受start命令
        restart : out std_logic;         -- 重启信号，触发所有神经元层初始化
        start_all : out std_logic        -- 启动所有层信号，触发一个时间步的处理
    );
end entity multi_cycle_cu;

-- ============================================================================
-- 架构名称: behavior
-- 功能描述: 采用三段式状态机设计，实现多时间步循环控制
-- 状态数量: 6个（reset, idle_wait, idle, init, update_wait, network_update）
-- ============================================================================
architecture behavior of multi_cycle_cu is

    -- ========== 内部信号定义 ==========
    signal present_state : mc_states;    -- 当前状态寄存器，保存FSM的当前状态
    signal next_state : mc_states;       -- 次态信号，由组合逻辑计算出的下一个状态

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
    -- 敏感信号: present_state, start, all_ready, stop
    -- 
    -- 状态机说明:
    --   本状态机实现多时间步循环控制：
    --   1. 初始化阶段: reset -> idle_wait -> idle
    --   2. 启动阶段: idle -> init (发送restart)
    --   3. 循环阶段: update_wait <-> network_update (多次迭代)
    --   4. 结束阶段: update_wait -> idle (当stop=1时)
    --   
    --   核心循环（时间步迭代）:
    --     update_wait (等待所有层完成) 
    --       -> network_update (启动新时间步)
    --       -> update_wait (等待完成)
    --       -> ... (重复N次)
    --       -> idle (stop=1时退出)
    -- ========================================================================
    state_evaluation : process(present_state, start, all_ready, stop )
    begin

        case present_state is

            -- ================================================================
            -- 状态: reset (复位状态)
            -- 功能: 系统初始化的起始状态
            -- 转换条件: 无条件跳转到idle_wait状态
            -- 说明: 此状态仅在系统复位后的第一个时钟周期出现
            -- ================================================================
            when reset =>
                next_state <= idle_wait;

            -- ================================================================
            -- 状态: idle_wait (空闲等待状态)
            -- 功能: 等待所有神经元层完成初始化并就绪
            -- 转换条件:
            --   - all_ready = 1: 所有层就绪，跳转到idle状态
            --   - all_ready = 0: 继续等待，保持在当前状态
            -- 说明: 这是上电后或处理完成后必经的等待阶段
            -- ================================================================
            when idle_wait =>
                if all_ready = '1' 
                then
                    next_state <= idle;
                else
                    next_state <= idle_wait;
                end if;

            -- ================================================================
            -- 状态: idle (空闲状态)
            -- 功能: 系统就绪，等待启动命令
            -- 转换条件:
            --   - start = 1: 收到启动命令，跳转到init状态开始处理
            --   - start = 0: 保持空闲状态
            -- 说明: 这是系统的主要待机状态，ready信号在此状态下为高电平
            --       在此状态下，时间步计数器被复位为0
            -- ================================================================
            when idle =>
                if start = '1' 
                then
                    next_state <= init;
                else
                    next_state <= idle;
                end if;

            -- ================================================================
            -- 状态: init (初始化状态)
            -- 功能: 初始化所有神经元层，准备开始时间步迭代
            -- 转换条件: 无条件跳转到update_wait状态
            -- 说明: 在此状态下，restart信号被置为高电平一个时钟周期，
            --       触发所有神经元层复位膜电位，准备接收新的输入序列
            -- ================================================================
            when init =>
                next_state <= update_wait;

            -- ================================================================
            -- 状态: update_wait (更新等待状态)
            -- 功能: 等待所有神经元层完成当前时间步的处理
            -- 转换条件:
            --   - all_ready = 0: 有层仍在处理，继续等待
            --   - all_ready = 1 且 stop = 1: 所有层完成且达到目标时间步，
            --                                返回idle状态
            --   - all_ready = 1 且 stop = 0: 所有层完成但还有更多时间步，
            --                                跳转到network_update执行下一时间步
            -- 说明: 这是多时间步循环的关键状态
            --       - stop信号来自外部时间步计数器的比较结果
            --       - all_ready是所有神经元层ready信号的AND
            -- ================================================================
            when update_wait =>
                if all_ready = '1' 
                then
                    if stop = '1' 
                    then
                        next_state <= idle;          -- 处理完成，返回空闲
                    else
                        next_state <= network_update; -- 继续下一时间步
                    end if;
                else
                    next_state <= update_wait;       -- 继续等待
                end if;

            -- ================================================================
            -- 状态: network_update (网络更新状态)
            -- 功能: 启动所有神经元层执行一个新的时间步
            -- 转换条件: 无条件跳转到update_wait状态
            -- 说明: 在此状态下:
            --       1. start_all信号被置为高电平，触发所有层开始处理
            --       2. cycles_cnt_en信号被置为高电平，时间步计数器递增
            --       3. 持续一个时钟周期后返回update_wait等待完成
            -- ================================================================
            when network_update =>
                next_state <= update_wait;

            -- ================================================================
            -- 状态: others (非法状态)
            -- 功能: 容错处理，捕获所有未定义的状态
            -- 转换条件: 跳转到reset状态
            -- 说明: 安全机制，防止状态机进入未定义状态
            -- ================================================================
            when others =>
                next_state <= reset;


        end case;

    end process state_evaluation;

    -- ========================================================================
    -- 进程名称: output_evaluation (输出评估进程)
    -- 类型: 组合逻辑 (Moore状态机输出)
    -- 功能描述: 根据当前状态，生成相应的控制输出信号
    -- 敏感信号: present_state
    -- 设计方法: 采用默认值 + 特殊状态覆盖的方式，避免产生锁存器
    -- 
    -- 输出信号功能说明:
    --   ready: 控制器就绪标志（仅在idle状态为高）
    --   start_all: 启动所有层信号（仅在network_update状态为高）
    --   cycles_cnt_en: 时间步计数器使能（仅在network_update状态为高）
    --   cycles_cnt_rst_n: 时间步计数器复位（在reset和idle状态为低）
    --   restart: 神经元层重启信号（仅在init状态为高）
    -- ========================================================================
    output_evaluation : process(present_state )
    begin
        -- ====================================================================
        -- 默认输出值设置
        -- 说明: 先将所有输出设置为默认（非激活）状态，然后在case语句中
        --       根据具体状态覆盖需要激活的信号。确保组合逻辑完备。
        -- ====================================================================
        ready <= '0';                -- 默认系统未就绪
        start_all <= '0';            -- 默认不启动层处理
        cycles_cnt_en <= '0';        -- 默认禁止时间步计数
        cycles_cnt_rst_n <= '1';     -- 默认不复位时间步计数器（高电平表示不复位）
        restart <= '0';              -- 默认不重启神经元层

        case present_state is

            -- ================================================================
            -- 状态输出: reset
            -- 功能: 复位时间步计数器
            -- 输出信号:
            --   - cycles_cnt_rst_n = 0: 复位时间步计数器到0
            -- 说明: 系统上电复位时执行
            -- ================================================================
            when reset =>
                cycles_cnt_rst_n <= '0';

            -- ================================================================
            -- 状态输出: idle_wait
            -- 功能: 等待所有层就绪，系统未准备好接受命令
            -- 输出信号:
            --   - ready = 0: 系统未就绪（显式设置，虽然默认值已为0）
            -- 说明: 在所有神经元层初始化完成前保持此状态
            -- ================================================================
            when idle_wait =>
                ready <= '0';

            -- ================================================================
            -- 状态输出: idle
            -- 功能: 系统空闲就绪，可以接受启动命令；复位时间步计数器
            -- 输出信号:
            --   - ready = 1: 系统就绪，可接受start命令
            --   - cycles_cnt_rst_n = 0: 复位时间步计数器，准备新的处理周期
            -- 说明: 这是用户可以发送启动命令的唯一状态
            --       每次回到idle状态，时间步计数器都会复位
            -- ================================================================
            when idle =>
                ready <= '1';
                cycles_cnt_rst_n <= '0';

            -- ================================================================
            -- 状态输出: init
            -- 功能: 初始化所有神经元层
            -- 输出信号:
            --   - restart = 1: 发送重启信号到所有神经元层
            -- 说明: 此信号持续一个时钟周期，触发所有神经元复位膜电位
            --       为后续的时间步迭代做准备
            -- ================================================================
            when init =>
                restart <= '1';

            -- ================================================================
            -- 状态输出: update_wait
            -- 功能: 等待所有层完成当前时间步的处理
            -- 输出信号:
            --   - start_all = 0: 不启动新的处理
            --   - cycles_cnt_en = 0: 不递增时间步计数器
            -- 说明: 显式设置为0（虽然默认值已为0），表明在等待状态
            --       这个状态是多时间步循环的同步点
            -- ================================================================
            when update_wait =>
                start_all <= '0';
                cycles_cnt_en <= '0';

            -- ================================================================
            -- 状态输出: network_update
            -- 功能: 启动所有层执行新的时间步，并递增时间步计数器
            -- 输出信号:
            --   - start_all = 1: 启动所有神经元层处理当前时间步的输入
            --   - cycles_cnt_en = 1: 使能时间步计数器，在时钟上升沿递增
            -- 说明: 这是多时间步循环的核心动作
            --       1. start_all触发所有层开始处理（类似multi_input的start）
            --       2. cycles_cnt_en使时间步计数从t递增到t+1
            --       3. 持续一个时钟周期后返回update_wait等待完成
            -- 
            -- 时序关系:
            --   T0: network_update, start_all=1, cnt: n->n+1
            --   T1: update_wait, 所有层开始处理
            --   T2-TN: update_wait, 等待所有层完成
            --   TN+1: network_update 或 idle (取决于stop信号)
            -- ================================================================
            when network_update =>
                start_all <= '1';
                cycles_cnt_en <= '1';

            -- ================================================================
            -- 状态输出: others
            -- 功能: 非法状态的安全输出
            -- 输出信号:
            --   - cycles_cnt_rst_n = 0: 复位时间步计数器
            -- 说明: 在非法状态下，复位计数器以防止错误累积
            -- ================================================================
            when others =>
                cycles_cnt_rst_n <= '0';


        end case;

    end process output_evaluation;

    -- ========================================================================
    -- 架构结束
    -- 
    -- 模块总结:
    --   本控制器是脉冲神经网络的顶层时序控制器，负责管理网络在时间
    --   维度上的演化。通过循环执行多个时间步，实现时序信息处理。
    -- 
    -- 工作原理:
    --   脉冲神经网络不是静态的，而是动态时序系统。神经元的膜电位在
    --   每个时间步都会更新，输出脉冲的时序包含重要信息。
    -- 
    --   例如在视频处理中:
    --     时间步0: 输入第1帧 -> 网络处理 -> 输出脉冲模式0
    --     时间步1: 输入第2帧 -> 网络处理 -> 输出脉冲模式1
    --     时间步2: 输入第3帧 -> 网络处理 -> 输出脉冲模式2
    --     ...
    --     时间步N: 输入第N帧 -> 网络处理 -> 输出脉冲模式N
    --   
    --   每个时间步的输出都依赖于:
    --     1. 当前时间步的输入
    --     2. 神经元的历史状态（膜电位）
    --     3. 网络的时序动力学（泄漏、积分、发放）
    -- 
    -- 与外部模块的协作:
    --   1. 时间步计数器 (multi_cycle_datapath):
    --      - cycles_cnt_en: 控制计数器递增
    --      - cycles_cnt_rst_n: 控制计数器复位
    --      - 计数器值用于索引输入数据和判断何时停止
    --   
    --   2. 所有神经元层:
    --      - restart: 初始化所有层的神经元
    --      - start_all: 启动所有层处理当前时间步
    --      - all_ready: 反馈所有层是否完成处理
    --   
    --   3. 外部控制器:
    --      - start: 外部启动信号
    --      - stop: 外部停止信号（通常来自计数器比较器）
    --      - ready: 反馈控制器状态
    -- 
    -- 典型时序流程:
    --   T0: idle, ready=1, 等待启动
    --   T1: start=1检测到, 进入init
    --   T2: init, restart=1, 初始化所有神经元
    --   T3: update_wait, 等待all_ready=1
    --   T4: network_update, start_all=1, cycles_cnt++, 启动时间步0
    --   T5-TN: update_wait, 等待时间步0完成
    --   TN+1: network_update, start_all=1, cycles_cnt++, 启动时间步1
    --   ... (重复多个时间步)
    --   TM: update_wait, stop=1检测到, 返回idle
    --   TM+1: idle, ready=1, 等待下一次启动
    -- 
    -- 性能特点:
    --   - 同步控制: 所有层在同一时间步同步更新
    --   - 可配置时间步数: 通过stop信号灵活控制
    --   - 低开销: 控制逻辑简单，仅占用少量逻辑资源
    --   - 可扩展: 支持任意数量的神经元层
    -- 
    -- 应用场景:
    --   1. 视频流处理: 每帧作为一个时间步
    --   2. 语音识别: 每个时间窗口作为一个时间步
    --   3. 时序模式分类: 序列数据的逐步处理
    --   4. 动态系统仿真: 模拟神经元的时间演化
    --   5. 事件驱动计算: 异步事件流的同步处理
    -- ========================================================================

end architecture behavior;

