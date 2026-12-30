# quadrotor-safety-certified-residual-rl

**Safety-Certified Trust-Region Residual Learning for Adaptive Super-Twisting Quadrotor Control under Wind Gusts**

风阵条件下自适应超螺旋四旋翼安全认证信任域残差学习 —— MATLAB 配套仿真代码与复现脚本。

> **About（GitHub 仓库描述栏，可直接粘贴）**
> Safety-certified trust-region residual RL for quadrotor tracking under wind gusts: adaptive super-twisting SMC/NDOB, offline TD3+BC/CQL/IQL, and command-level CBF safety layer (MATLAB simulation).

中文描述备选：面向风阵下四旋翼轨迹跟踪的安全认证信任域残差学习：自适应超螺旋滑模/NDOB 名义控制、离线残差强化学习与指令级 CBF 安全层（MATLAB 纯仿真）。

---

## 1. 项目简介

本仓库为论文《风阵条件下自适应超螺旋四旋翼安全认证信任域残差学习》的配套代码。针对风阵、气动阻力、执行器滞后与传感器噪声下鲁棒性与安全约束难以兼顾的问题，采用**「名义解析控制 + 离线残差学习 + 可认证安全层」**的分层架构：

1. **名义控制器**：自适应超螺旋滑模控制（ASTSMC，滑模增益随 $|S|$ 有界调度，上限为名义增益 2 倍）+ 姿态环非线性扰动观测器（NDOB，在线估计补偿匹配角扰动），统一 RK4 六自由度四旋翼模型。
2. **离线安全残差学习**：以 50 个回合 × 1 000 步采集的 **50 000 条零碰撞安全转移**为唯一训练数据，对比 TD3+BC、CQL、IQL、BC-only 与 online TD3；actor 由 $k_p=3$ 比例残差先验初始化，部署输出为 $a=a_{\rm nom}+\Delta a$ 中的有界残差 $\Delta a$。
3. **信任域权限调节与 CBF 安全层**：位置误差 $\|e_p\|<0.1\,{\rm m}$ 时关闭残差，闭环严格恢复名义 ASTSMC/NDOB；独立于学习策略的指令级控制障碍函数（CBF）施加高度障碍约束，并配合倾角/推力/执行器限幅。

全部结果为 **MATLAB 纯仿真**，未经真实飞行或硬件在环验证，不得用于真实无人机或任何安全关键系统，详见 [CODE_DECLARATION.md](CODE_DECLARATION.md)。

## 2. 主要结论

- 门控离线残差策略相对自适应名义基座将留出阶跃加权 IAE 降低约 **29%**，运动参考轨迹（圆/螺旋/8 字）跟踪性能与名义控制器一致。
- 信任域门控消除无门控策略在运动轨迹上的性能波动，并严格保持名义闭环；CBF 压力测试中开启安全层零碰撞、关闭时 100% 碰撞。
- TD3+BC 与 IQL 基本持平，CQL 更保守；BC-only 与 online TD3 在留出阶跃上弱于 TD3+BC，验证了 BC 正则与离线约束的必要性。
- 学习残差并非在全部指标上占优，收益主要体现在控制能量与力矩总变差略降及架构的可认证性。

## 3. 目录结构

```text
quadrotor-safety-certified-residual-rl/
├── LICENSE                       # MIT 许可证
├── CODE_DECLARATION.md           # 代码声明（用途、许可、免责与引用）
├── .gitignore                    # 排除大型 .mat / 文档二进制文件
├── QuadrotorMathematicalModel.m  # 四旋翼动力学与旋转矩阵
├── paper/                        # 配置、名义控制器、仿真、评估与绘图脚本
│   ├── README.md                 # 详细运行说明
│   ├── quad_default_config.m     # 默认参数（cfg.ctrl.type='asts'）
│   ├── quad_ctrl_step.m          # ASTSMC/NDOB + 残差 + CBF
│   ├── quad_simulate.m           # 闭环仿真
│   ├── quad_eval_offline_mc.m    # 基座 vs 离线 RL 的 10 种子评估
│   └── eval_cql_iql.m            # CQL / IQL 评估
├── RL/                           # 观测/奖励/安全滤波、数据集采集与离线训练
│   ├── generate_offline_data.m   # 采集 50 000 条安全转移
│   ├── rl_train_offline.m        # TD3+BC 训练
│   ├── train_cql_offline.m       # CQL 训练
│   ├── train_iql_offline.m       # IQL 训练
│   ├── train_bc_offline.m        # BC-only 基线
│   └── train_online_td3.m        # online TD3 基线
├── SMC/                          # 滑模面与增益来源归档
└── legacy_pid/                   # 早期 PID 基线归档（主线不加载）
```

## 4. 快速开始

需要 MATLAB（建议 R2024a 及以上）及 Deep Learning Toolbox、Optimization Toolbox。

```matlab
addpath('paper','RL','SMC');

% 1. 名义 ASTSMC/NDOB 单次仿真
cfg = quad_default_config();
cfg.ref.mode = 'circle';
res = quad_simulate(cfg);

% 2. 采集 50 000 条离线安全转移（种子 2025）
data = generate_offline_data(50, 1000, 2025);

% 3. 离线 TD3+BC 训练（5 epochs x 500 steps, BC weight 10, prior kp=3）
[agent, stats] = rl_train_offline(5, 500, 10.0, 3.0, 1e-5);

% 4. 基座 vs 门控离线 RL 的 10 种子 Monte Carlo 评估
res = quad_eval_offline_mc('RL/rl_agent_offline.mat', 10, 20, true, ...
                           'montecarlo_offline_gated.mat', 0.10);
```

完整运行顺序与基线复现命令见 [paper/README.md](paper/README.md)。

## 5. 数据与可复现性

为控制仓库体积，训练所得智能体权重与大于 1 MB 的离线数据集 `.mat` 未随包发布，可由 `RL/generate_offline_data.m` 与 `RL/train_*.m` 重新生成；运行 `paper/` 下的评估与绘图脚本即可复现论文表格与曲线。随机种子在配置中固定（数据采集 2025，评估种子 1001 等）。

## 6. 许可与引用

采用 [MIT License](LICENSE)。若使用本代码，请保留 `LICENSE` 与 `CODE_DECLARATION.md`，并引用对应发表版本（作者与发表信息待补充）：

```bibtex
@article{quadrotor_safety_certified_trust_region_residual_rl,
  title={Safety-Certified Trust-Region Residual Learning for Adaptive Super-Twisting Quadrotor Control under Wind Gusts},
  author={The Authors},
  year={2026},
  note={MATLAB simulation code: quadrotor-safety-certified-residual-rl}
}
```

## 7. 建议的 GitHub Topics

`quadrotor` `uav` `sliding-mode-control` `super-twisting` `control-barrier-function` `safety-critical-control` `offline-reinforcement-learning` `residual-learning` `disturbance-observer` `matlab-simulation`
