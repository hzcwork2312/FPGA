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


-- 标准库引用
library ieee;
use ieee.std_logic_1164.all;     -- 标准逻辑类型库
use ieee.numeric_std.all;         -- 数值运算库（signed, unsigned）
library work;
use work.spiker_pkg.all;          -- 自定义包（神经元状态类型定义等）

-------------------------------------------------------------------------------
-- 实体名称: full_accelerator
-- 功能描述: SNN加速器顶层封装模块
--          主要功能：
--          1. 串行输入接口 → 40位并行输入（通过地址解码器和寄存器阵列）
--          2. 内部SNN网络处理（40输入-128隐藏层-10输出）
--          3. 10位并行输出 → 串行输出接口（通过多路复用器）
-------------------------------------------------------------------------------
entity full_accelerator is
    generic (
        n_cycles            : integer := 73;  -- 时间步数（AudioMNIST数据集的时间维度）
        cycles_cnt_bitwidth : integer := 8    -- 时间步计数器位宽（2^8=256 > 73）
    );
    port (
        -- ========== 时钟和复位信号 ==========
        clk          : in std_logic;                        -- 系统时钟
        rst_n        : in std_logic;                        -- 异步复位，低电平有效
        
        -- ========== 控制信号 ==========
        start        : in std_logic;                        -- 启动信号，开始处理
        sample_ready : in std_logic;                        -- 输入样本准备就绪信号
        ready        : out std_logic;                       -- 处理完成信号
        sample       : out std_logic;                       -- 请求新样本信号
        
        -- ========== 串行输入数据接口 ==========
        in_spike      : in std_logic;                       -- 输入脉冲数据（1位串行）
        in_spike_addr : in std_logic_vector(5 downto 0);    -- 输入地址（选择40个输入中的哪一个）
        
        -- ========== 串行输出数据接口 ==========
        out_spike      : out std_logic;                     -- 输出脉冲数据（1位串行）
        out_spike_addr : in std_logic_vector(3 downto 0)    -- 输出地址（选择10个输出中的哪一个）
    );
end entity full_accelerator;

architecture behavior of full_accelerator is

    -------------------------------------------------------------------------------
    -- 组件声明：声明内部使用的子模块
    -------------------------------------------------------------------------------
    
    -- 组件1: SNN神经网络核心
    -- 功能：实现40输入-128隐藏层-10输出的LIF神经网络
    component network is
        generic (
            n_cycles : integer := 73;
            cycles_cnt_bitwidth : integer := 8
        );
        port (
            clk          : in std_logic;
            rst_n        : in std_logic;
            start        : in std_logic;
            sample_ready : in std_logic;
            ready        : out std_logic;
            sample       : out std_logic;
            in_spikes    : in std_logic_vector(39 downto 0);   -- 40位并行输入
            out_spikes   : out std_logic_vector(9 downto 0)    -- 10位并行输出
        );
    end component;

    -- 组件2: 地址解码器
    -- 功能：将6位二进制地址转换为64位独热码（one-hot encoding）
    --      例如：地址3 → 64位向量中只有第3位为1，其余为0
    component decoder is
        generic (
            bitwidth : integer := 6                                  -- 输入地址位宽
        );
        port (
            encoded_in  : in std_logic_vector(bitwidth-1 downto 0);       -- 输入：6位地址
            decoded_out : out std_logic_vector(2**bitwidth-1 downto 0)    -- 输出：64位独热码
        );
    end component;

    -- 组件3: 16选1多路复用器
    -- 功能：根据4位选择信号，从16个输入中选择1个输出
    component mux_16to1 is
        port (
            mux_sel : in std_logic_vector(3 downto 0);   -- 4位选择信号（可选择0-15）
            in0     : in std_logic;                      -- 输入0
            in1     : in std_logic;                      -- 输入1
            in2     : in std_logic;                      -- 输入2
            in3     : in std_logic;                      -- 输入3
            in4     : in std_logic;                      -- 输入4
            in5     : in std_logic;                      -- 输入5
            in6     : in std_logic;                      -- 输入6
            in7     : in std_logic;                      -- 输入7
            in8     : in std_logic;                      -- 输入8
            in9     : in std_logic;                      -- 输入9
            in10    : in std_logic;                      -- 输入10
            in11    : in std_logic;                      -- 输入11
            in12    : in std_logic;                      -- 输入12
            in13    : in std_logic;                      -- 输入13
            in14    : in std_logic;                      -- 输入14
            in15    : in std_logic;                      -- 输入15
            mux_out : out std_logic                      -- 选中的输出
        );
    end component;

    -- 组件4: 1位寄存器
    -- 功能：可使能的D触发器，用于存储输入脉冲数据
    component reg is
        port (
            clk     : in std_logic;                      -- 时钟
            en      : in std_logic;                      -- 使能信号（1=允许更新）
            reg_in  : in std_logic;                      -- 输入数据
            reg_out : out std_logic                      -- 输出数据
        );
    end component;

    -------------------------------------------------------------------------------
    -- 内部信号声明
    -------------------------------------------------------------------------------
    signal en         : std_logic_vector(63 downto 0);   -- 解码器输出的使能信号（64位独热码）
    signal in_spikes  : std_logic_vector(63 downto 0);   -- 40个输入寄存器的输出（扩展到64位）
    signal out_spikes : std_logic_vector(9 downto 0);    -- SNN网络的10位并行输出

begin

    -------------------------------------------------------------------------------
    -- 输入寄存器阵列生成
    -- 功能：将串行输入转换为40位并行输入
    -- 原理：
    --   1. 地址解码器将in_spike_addr转换为64位独热码en
    --   2. 只有en[i]=1的寄存器会更新数据
    --   3. 40个寄存器的输出组成40位并行向量in_spikes
    -------------------------------------------------------------------------------
    spikes : for i in 0 to 39
    generate
        spike_reg_i : reg
            port map(
                clk     => clk,                          -- 系统时钟
                en      => en(i),                        -- 使能（只有地址匹配时为1）
                reg_in  => in_spike,                     -- 串行输入数据
                reg_out => in_spikes(i)                  -- 并行输出的第i位
            );
    end generate spikes;

    -------------------------------------------------------------------------------
    -- 输入地址解码器实例化
    -- 功能：将6位地址in_spike_addr解码为64位独热码en
    -- 例如：in_spike_addr=5 → en[5]=1, en[其他]=0
    -------------------------------------------------------------------------------
    input_decoder : decoder
        generic map(
            bitwidth => 6                                -- 6位地址
        )
        port map(
            encoded_in  => in_spike_addr,                -- 输入：6位地址（0-39）
            decoded_out => en                            -- 输出：64位独热码
        );

    -------------------------------------------------------------------------------
    -- 输出多路复用器实例化
    -- 功能：根据out_spike_addr选择10个输出神经元中的一个
    -- 注意：16个输入中只连接了前10个，后6个接地
    -------------------------------------------------------------------------------
    output_mux : mux_16to1
        port map(
            mux_sel => out_spike_addr,                   -- 4位选择信号（0-9有效）
            in0     => out_spikes(0),                    -- 输出神经元0
            in1     => out_spikes(1),                    -- 输出神经元1
            in2     => out_spikes(2),                    -- 输出神经元2
            in3     => out_spikes(3),                    -- 输出神经元3
            in4     => out_spikes(4),                    -- 输出神经元4
            in5     => out_spikes(5),                    -- 输出神经元5
            in6     => out_spikes(6),                    -- 输出神经元6
            in7     => out_spikes(7),                    -- 输出神经元7
            in8     => out_spikes(8),                    -- 输出神经元8
            in9     => out_spikes(9),                    -- 输出神经元9
            in10    => '0',                              -- 未使用，接地
            in11    => '0',                              -- 未使用，接地
            in12    => '0',                              -- 未使用，接地
            in13    => '0',                              -- 未使用，接地
            in14    => '0',                              -- 未使用，接地
            in15    => '0',                              -- 未使用，接地
            mux_out => out_spike                         -- 串行输出
        );

    -------------------------------------------------------------------------------
    -- SNN神经网络核心实例化
    -- 功能：实现40输入-128隐藏层-10输出的LIF神经网络
    -- 处理流程：
    --   1. 接收40位并行输入in_spikes
    --   2. 执行73个时间步的神经元动力学计算
    --   3. 输出10位并行结果out_spikes
    -------------------------------------------------------------------------------
    snn : network
        generic map(
            n_cycles            => n_cycles,             -- 时间步数 = 73
            cycles_cnt_bitwidth => cycles_cnt_bitwidth   -- 计数器位宽 = 8
        )
        port map(
            -- 时钟和控制
            clk          => clk,                         -- 系统时钟
            rst_n        => rst_n,                       -- 复位信号
            start        => start,                       -- 启动信号
            sample_ready => sample_ready,                -- 样本就绪
            
            -- 状态输出
            ready        => ready,                       -- 处理完成
            sample       => sample,                      -- 请求新样本
            
            -- 数据接口（并行）
            in_spikes    => in_spikes(39 downto 0),      -- 40位并行输入
            out_spikes   => out_spikes                   -- 10位并行输出
        );

-------------------------------------------------------------------------------
-- 架构结束
-------------------------------------------------------------------------------
end architecture behavior;

