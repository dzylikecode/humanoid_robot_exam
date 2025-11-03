# planar2r

Planar 2 Revolute

二自由度机器人的运动学

![alt text](figures/trajectory.png)

## quick start

```bash
# linux / macOS
curl -fsSL https://xmake.io/shget.text | bash
# windows (powershell)
wget https://xmake.io/shget.text -O - | bash
# run test
xmake run planar2r_test
# figure
xmake run figure
```

## 原理

### 正运动学


```math
P = l_1 e^{i \theta_1} + l_2 e^{i (\theta_1 + \theta_2)}
```

速度，则就是求导得到 Jacobian 矩阵

### 逆运动学

```math
P = x + y i = r e^{i \phi} = e^{i \theta_1} (l_1 + l_2 e^{i \theta_2})
```

考虑模长, 可以解得 $`\theta_2`$

```math
r = | P | = | l_1 + l_2 e^{i \theta_2} | \Leftrightarrow \text{余弦定理}
```

考虑角度, 结合得到的 $`\theta_2`$

```math
e^{i \theta_1} = \frac{P}{l_1 + l_2 e^{i \theta_2}} \Leftrightarrow \theta_1 = \arg(P) - \arg(l_1 + l_2 e^{i \theta_2})
```

### 插值

多项式插值：

假设边界约束为：

```math
P(t_0) = P_0, P(t_f) = P_f, \dot{P}(t_0) = V_0, \dot{P}(t_f) = V_f
```

四个约束，可以构造三次多项式, 求解系数：

```math
P(t) = a_0 + a_1 t + a_2 t^2 + a_3 t^3
```

归一化为：

```math
P(\alpha) = b_0 + b_1 \alpha + b_2 \alpha^2 + b_3 \alpha^3, t = t_0 + \alpha T, \alpha \in [0, 1]
```

约束为：

```math
G(0) = P_0, G(1) = P_f, \dot{G}(0) = V_0 T = V_{g0}, \dot{G}(1) = V_f T = V_{gf}
```

即：

```math
\begin{cases}
b_0 = P_0 \\
b_1 = V_{g0} \\
b_2 = 3 (P_f - P_0) - 2 V_{g0} - V_{gf} \\
b_3 = -2 (P_f - P_0) + V_{g0} + V_{gf}
\end{cases}
```

> 本质就是 Hermit 多项式插值

## 依赖

- eigen

## 测试

采用 Google Test 框架

```bash
xmake run planar2r_test
```

## 画图

[matplotplusplus](https://github.com/alandefreitas/matplotplusplus)


linux 上的依赖

```bash
sudo apt install -y gnuplot
```

## 工具链

采用 [xmake](https://xmake.io/guide/quick-start.html) 作为工具链：

安装步骤：见[教程](https://xmake.io/guide/quick-start.html#installation)

---

生成 vscode 的配置(针对 clangd):

```lua
add_rules("plugin.compile_commands.autoupdate",{outputdir =".vscode"})
```

或者

```bash
xmake project -k compile_commands .vscode
```

## vscode 环境

语言提示服务> clangd：[插件](https://marketplace.visualstudio.com/items?itemName=llvm-vs-code-extensions.vscode-clangd) | [官网](https://clangd.llvm.org/) | [配置](https://clangd.llvm.org/installation)

调试工具> CodeLLDB：[插件](https://marketplace.visualstudio.com/items?itemName=vadimcn.vscode-lldb)

## issue

安装了包之后，可能需要重启 vscode 来让 clangd 识别新安装的包。

---

vscode 默认是 c++14 的提示，需要配置c++17。比如 Optional 特性需要这个

```lua
set_languages("c++20")
```

- 尝试了 23 不起作用，17 和 20 都是可以的

## 来源

使用 c++，完成二自由度平面机器人的正逆解。

机器人模型如右图所示。

要求：将该机器人模型抽象为 c++类，内部实现运动学求解，对外提供正逆运动求解接口、速度映射接口，以及对接口的相关验证测试代码。

加分项：完成末端 3 次多项式插值轨迹（起点终点自定义），通过上面的接口求解关节角，保存到文件，在 excel/matlab 中绘制曲线图。

注意：良好的编程习惯与团队协作能力，会体现在模块化编程思想、接口设计中
