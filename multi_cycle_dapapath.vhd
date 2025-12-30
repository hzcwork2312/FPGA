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
-- 实体: multi_cycle_datapath
-- 功能: 多周期控制器的数据路径部分
-- 描述: 实现脉冲神经网络(SNN)的时间步计数和终止检测
--       通过计数器和比较器实现固定时间步数的循环控制
--
-- 工作原理：
--   1. 计数器从0开始，每个时钟周期递增
--   2. 当计数达到 n_cycles+1 时，输出stop信号
--   3. 控制单元收到stop信号后停止网络运行
--
-- 应用场景：
--   在神经网络的推理过程中，需要运行固定数量的时间步（例如73步）
--   每个时间步处理一帧输入数据，累积脉冲信息
--   完成所有时间步后，输出最终的分类结果
--
-- 设计特点：
--   - 数据路径与控制逻辑分离（DP + CU架构）
--   - 参数化时间步数量（可配置）
--   - 简单高效，资源占用小
---------------------------------------------------------------------------------
entity multi_cycle_dapapath is
    generic (
        cycles_cnt_bitwidth : integer := 8;    // 计数器位宽（8位可计数到255）
        n_cycles : integer := 73               // 目标时间步数（默认73步）
    );
    port (
        -- ========== 输入信号 ==========
        clk : in std_logic;                    // 系统时钟
        cycles_cnt_en : in std_logic;          // 计数器使能（来自控制单元）
        cycles_cnt_rst_n : in std_logic;       // 计数器复位（低有效，来自控制单元）
        
        -- ========== 输出信号 ==========
        stop : out std_logic                   // 停止信号（反馈给控制单元）
                                               // 当计数达到n_cycles+1时输出1
    );
end entity multi_cycle_dapapath;

architecture behavior of multi_cycle_dapapath is

    ---------------------------------------------------------------------------------
    -- 组件声明: cnt (计数器)
    -- 功能: 可复位的递增计数器
    -- 说明: 在使能信号有效时，每个时钟周期递增1
    ---------------------------------------------------------------------------------
    component cnt is
        generic (
            N : integer := 8;                  // 计数器位宽
            rst_value : integer := 0           // 复位值（默认从0开始）
        );
        port (
            clk : in std_logic;                // 时钟信号
            cnt_en : in std_logic;             // 使能信号（1=计数，0=保持）
            cnt_rst_n : in std_logic;          // 复位信号（低有效）
            cnt_out : out std_logic_vector(N-1 downto 0)  // 计数器输出
        );
    end component;

    ---------------------------------------------------------------------------------
    -- 组件声明: cmp_eq (相等比较器)
    -- 功能: 比较两个无符号数是否相等
    -- 说明: 当in0 == in1时，输出cmp_out=1
    ---------------------------------------------------------------------------------
    component cmp_eq is
        generic (
            N : integer := 8                   // 数据位宽
        );
        port (
            in0 : in std_logic_vector(N-1 downto 0);  // 比较数0（计数器当前值）
            in1 : in std_logic_vector(N-1 downto 0);  // 比较数1（目标值）
            cmp_out : out std_logic                   // 比较结果：in0 == in1
        );
    end component;

    ---------------------------------------------------------------------------------
    -- 内部信号声明
    ---------------------------------------------------------------------------------
    signal cycles_cnt : std_logic_vector(cycles_cnt_bitwidth-1 downto 0);  // 当前计数值

begin

    ---------------------------------------------------------------------------------
    -- 时间步计数器实例化
    -- 功能: 记录当前执行的时间步编号
    -- 工作过程:
    --   1. 复位时: cycles_cnt = 0
    --   2. 使能时: 每个时钟周期 cycles_cnt = cycles_cnt + 1
    --   3. 计数范围: 0, 1, 2, ..., n_cycles, n_cycles+1, ...
    --
    -- 示例（n_cycles=73）：
    --   时钟周期  | cnt_en | cnt_rst_n | cycles_cnt
    --   ---------|--------|-----------|------------
    --   0        |   X    |     0     |     0      (复位)
    --   1        |   1    |     1     |     1      (开始计数)
    --   2        |   1    |     1     |     2
    --   ...      |  ...   |    ...    |    ...
    --   73       |   1    |     1     |    73
    --   74       |   1    |     1     |    74      (到达n_cycles+1，触发stop)
    ---------------------------------------------------------------------------------
    cycles_counter : cnt
        generic map(
            N => cycles_cnt_bitwidth           // 计数器位宽（8位）
        )
        port map(
            clk => clk,                        // 输入：系统时钟
            cnt_en => cycles_cnt_en,           // 输入：计数使能（来自CU）
            cnt_rst_n => cycles_cnt_rst_n,     // 输入：复位信号（来自CU）
            cnt_out => cycles_cnt              // 输出：当前计数值
        );

    ---------------------------------------------------------------------------------
    -- 终止条件比较器实例化
    -- 功能: 检测是否完成所有时间步
    -- 工作原理:
    --   比较 cycles_cnt 是否等于 (n_cycles + 1)
    --   
    -- 为什么是 n_cycles+1 而不是 n_cycles？
    --   因为计数从0开始，时间步编号为 0, 1, 2, ..., n_cycles-1, n_cycles
    --   共 n_cycles+1 个值（包括0）
    --   例如：n_cycles=73 时，实际执行时间步 0~73，共74个周期
    --   当计数到74时，表示所有73个时间步已完成
    --
    -- 输出：
    --   stop = 1：已完成所有时间步，网络应停止
    --   stop = 0：还在处理中，继续运行
    --
    -- 示例（n_cycles=73）：
    --   cycles_cnt | n_cycles+1 | stop
    --   -----------|-------------|------
    --      0       |     74      |  0
    --      1       |     74      |  0
    --     ...      |    ...      | ...
    --     73       |     74      |  0
    --     74       |     74      |  1   ← 触发停止！
    ---------------------------------------------------------------------------------
    cycles_cmp : cmp_eq
        generic map(
            N => cycles_cnt_bitwidth           // 比较器位宽
        )
        port map(
            in0 => cycles_cnt,                 // 输入0：当前计数值
            in1 => std_logic_vector(to_unsigned(n_cycles + 1, cycles_cnt_bitwidth)),
                                               // 输入1：目标值（n_cycles+1）
                                               // to_unsigned：将整数转换为无符号向量
            cmp_out => stop                    // 输出：停止信号（反馈给CU）
        );


end architecture behavior;

---------------------------------------------------------------------------------
-- 架构结束
--
-- 数据流图：
--   
--   clk ────────┐
--               ↓
--   cnt_en ──→ [cnt 计数器] ──→ cycles_cnt ──┐
--               ↑                             ↓
--   cnt_rst_n ──┘                       [cmp_eq 比较器] ──→ stop
--                                             ↑
--                                    n_cycles+1 (常量)
--
-- 时序示例（n_cycles=3的简化版本）：
--   
--   周期 | cnt_rst_n | cnt_en | cycles_cnt | stop | 说明
--   -----|-----------|--------|------------|------|------------------
--     0  |     0     |   X    |      0     |  0   | 复位
--     1  |     1     |   1    |      1     |  0   | 时间步0处理
--     2  |     1     |   1    |      2     |  0   | 时间步1处理
--     3  |     1     |   1    |      3     |  0   | 时间步2处理
--     4  |     1     |   1    |      4     |  1   | 完成！触发stop
--
-- 与控制单元的协作：
--   控制单元(CU)根据stop信号决定下一步操作：
--   - stop=0：继续运行，发送restart信号给各层神经元
--   - stop=1：停止运行，输出ready信号，等待下一批数据
--
-- 硬件资源（典型FPGA）：
--   - 计数器(cnt): 8个触发器 + 8位加法器
--   - 比较器(cmp_eq): 8个XOR门 + 1个AND树
--   - 总资源: 约15-20个LUT，8个FF
--   - 延迟: 约2-3ns
--
-- 应用示例：
--   在MNIST手写数字识别任务中：
--   - 输入图像被编码为40个脉冲通道
--   - 网络运行73个时间步处理这些脉冲
--   - 每个时间步累积脉冲信息
--   - 73步后，输出层10个神经元的脉冲计数表示分类结果
--   - 脉冲最多的神经元对应识别的数字
--
-- 扩展性：
--   - 修改n_cycles可适应不同的任务需求
--   - 修改cycles_cnt_bitwidth可支持更长的时间步
--   - 例如：bitwidth=10 可支持最多1023个时间步
--
-- 设计思想：
--   采用"计数器+比较器"的经典模式
--   优点：逻辑简单、资源少、延迟低、易于验证
--   这是数字电路设计中实现定时控制的标准方法
---------------------------------------------------------------------------------
