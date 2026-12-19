# Simulink 转 C 与 HL-20 起落架验证

`simulink_to_c` 将支持代码生成的固定步长 Simulink 模型构建为 ERT C。开启验证时，同一组带时间戳的根端口输入分别进入普通仿真和软件在环（SIL）仿真。浮点信号逐值按绝对和相对容差判断，整数、布尔量和枚举量精确比较。所有端口的时间网格、维度和数据类型均须匹配。

## R2025a 独立起降仿真

使用 MATLAB R2025a、Simulink、Aerospace Blockset 和 Aerospace Toolbox。可直接使用仓库中的 [HL20_R2025a](HL20_R2025a) 目录，也可解压 [独立运行包](HL20_R2025a.zip)。保留目录结构，关闭同名模型后，在工程或解压根目录运行以下命令。

```matlab
cd HL20_R2025a
result = run_hl20_r2025a();                         % 基线起飞与降落
[takeoff,t] = run_hl20_steering("takeoff",0);     % 起飞保持中线
[landing,l] = run_hl20_steering("landing",-2);    % 降落滑跑左移 2 m
[stats,x] = run_hl20_directional("leftLow",true);  % 左侧低附着，协调制动与转向
[ref,y] = run_hl20_directional("leftLow",false);   % 独立防滑对照
```

| 入口 | 工况与输出 |
|---|---|
| `result = run_hl20_r2025a(false,"oleo",true)` | 油气支柱与独立防滑。起降记录写入 `result.RunFolder`。 |
| `monitor_hl20("landing","oleo",true)` | 监控单次降落。运行后模型保持打开，切换到其他入口前先关闭。 |
| `run_hl20_steering(mode,targetEast,enabled,halfStep)` | 正北跑道，横向目标 −2 至 +2 m，右正左负。第三项默认开启跟踪，第四项默认不减半步长。返回事件指标与全步长记录。 |
| `run_hl20_directional(surface,coordinated,halfStep)` | 返回降落指标与全步长记录。路面可选 `leftLow`、`rightLow`、`dry`、`low`。第二项控制方向协调，第三项设为 `true` 可将步长减半。 |

[轻触与卸载修正](HL20_R2025a.html#contact) 统一两种支柱在伸展止挡上的传力。三轮各压入 0.1 mm 时，默认模型向机体传递的支撑力从 2501.55 N 修正为 550 N。制动转向辅助现按当步前轮载荷和展开比例判断是否允许介入。在工程根目录执行 `addpath('tests')`、`verifyHL20ContactLimits()` 和 `verifyHL20ContactModel()` 可分别复测内核和发布模型。

[滑跑转向与曲线](HL20_R2025a.html#steering) 使用承重前轮控制起飞和降落滑跑。干燥静风下开启中线跟踪，离地时横向偏移从 4.555 m 减至 0.013 m，刹停时从 −0.200 m 变为 +0.001 m。转向会增加前轮侧向力。[10 组整机试验](HL20_R2025a/verification/steering.csv) 包含关闭跟踪、左右偏移、中线及步长减半对比。在根目录执行 `addpath('tests')` 和 `verifyHL20Steering()` 可完整复测。

[接地与收轮保护](HL20_R2025a.html#interlock) 在任一轮触地时禁止三条支腿收起。R2025a 下的 [36 组单轮承重试验](HL20_R2025a/verification/retraction_interlock.csv) 均阻止了误收轮。可在工程根目录执行 `addpath('tests')`、`verifyHL20Interlock()` 和 `verifyHL20GroundCommand()` 复测。互锁使用仿真几何与行程，未模拟真实上下锁机构。

[运行指南与交互曲线](HL20_R2025a.html#directional) 可在本地浏览器打开。[11 组整机记录](HL20_R2025a/verification/directional.csv) 显示，协调控制下左侧和右侧低附着的最大横向偏移分别为 0.88 m 和 0.51 m。协调控制在低速时根据轮轴力矩预测轮速。[优化前后对比](HL20_R2025a/verification/wheel_prediction_delta.csv) 显示，全低附着时，步长减半带来的制动偏航力矩峰值相对变化从 45.2% 降到 0.034%。这些结果用于仿真控制验证，不能用于结构定载或确定实际跑道长度。

[验证说明](gear/VALIDATION.md) 包含落震试验比对、制动台架、参数筛选和完整复测命令。若只需复核已有数据，在工程根目录执行以下命令。

```matlab
addpath('tests')
s = readtable("HL20_R2025a/verification/directional.csv","TextType","string");
previous = readtable("HL20_R2025a/verification/directional_previous.csv","TextType","string");
delta = checkHL20Prediction(s,previous)
```

## R2026a 源工程与三轮起降验证

源工程使用 MATLAB R2026a Update 3、Aerospace Blockset、Aerospace Toolbox 和官方示例依赖。生成 C 代码需安装 Simulink Coder 和 Embedded Coder。SIL 需要 MATLAB 支持的 C 编译器。收集模型和生成代码的覆盖率需要 Simulink Coverage。

从 `~/work/hl-20` 启动 MATLAB R2026a，在保留官方示例目录 `models/asbhl20` 的前提下执行以下命令。

```matlab
result = run_hl20_runway();
disp(result.Summary)
refined = verify_hl20_step(result.RunFolder);  % 可选，步长减半复测
```

- [新入口](run_hl20_runway.m) 自动打开项目，用 [构建脚本](gear/buildHL20Runway.m) 复制 `asbhl20vehicle/Vehicle` 到独立整机试验模型，保存并重新加载后运行。保留原气动表、地面效应、舵机、推力表、质量惯量和 ECEF 六自由度方程。静止时将气动角速率归一化分母下限设为 1 m/s。原库与原有 C / SIL 回归保持独立。
- [三轮内核](gear/landingGearStep.m) 从 eVTOL 移植并内嵌在 Vehicle → LandingGear GroundReaction。[适配层](gear/hl20Reaction.m) 将机体速度通过 DCMbe 转到北东地坐标系，将三轮合力和力矩反馈给 Vehicle，并保留三轮 WOW、GearCmprs、WheelSpeed、GearPos。[轮位](gear/hl20GearParameters.m) 取自 HL-20 原模型，顺序为左主、右主、前轮。刚度、阻尼、轮胎、制动力矩及 0.32 m 行程等为仿真假设。
- [试验驾驶逻辑](gear/hl20Pilot.m) 由姿态、角速度、速度、高度与承重状态反馈控制舵面、油门、收放和制动。两段仿真分别初始化，使用静风、海平面恒密度、恒重力、水平无限长跑道。起飞从静止开始，1 s 后满油门，170 s 开始抬轮，超过 2.5 m 收轮。降落从高度 20 m、空速 130 m/s、俯仰角 11.5°、下滑角 2.5° 开始，油门为零，起落架已放下。未预设飞行轨迹或接触时间。
- [判据](gear/checkHL20Runway.m) 检查连续承重、轮速、反馈一致性、行程、离地后无残余轮载、收轮、爬升，以及主轮先接地、接地后无整机弹离、制动力和稳定停车。离地取最后一次承重后的首个采样，接地取首次超过承重阈值的采样。滑跑距离按水平速度积分，降落滑跑截至速度首次低于 0.1 m/s。
- `result.RunFolder` 包含 `hl20_runway.slx`、原步长 1/1200 s 的两份 MAT 全量记录、100 Hz CSV、汇总及通过后的清单。半步长测试另写 `half_step.csv`。手动查看时先执行 `openProject(fullfile(pwd,'models','asbhl20'))`，再用 `open_system(result.ModelFile)`。默认起飞 180 s。降落将模型工作区的 `scenario` 改为 2，同时把停止时间改为 40 s。
- 当前验证仅覆盖这两个试验片段。未验证原示例自动驾驶与导航、完整连续航程、持续爬升、机尾擦地、实际跑道适用性或新增模型的 C / SIL 等价性。下文的原示例报告仅对应官方起落架。

以下为 R2026a 源工程原始试验记录。修正伸展止挡后的结果见 [R2025a 复测](HL20_R2025a.html#checks)。原试验起飞离地时刻 172.559 s，水平速度 104.29 m/s，滑跑 13,201.72 m，180 s 时高度 15.88 m。降落主轮接地时刻 6.120 s，下沉率 1.74 m/s，滑跑 1,307.77 m，30.725 s 时速度降至 0.1 m/s 以下。**起飞需要约 13.2 km 的理想跑道，离地后仍在减速。** 详情见 [起降曲线](hl20_runway.html) · [整机模型](out/runway/tpa55d2d1b_aea3_4908_a0a6_61f540c542c7/hl20_runway.slx) · [汇总](out/runway/tpa55d2d1b_aea3_4908_a0a6_61f540c542c7/summary.csv)。

步长减半复测通过。两段关键事件时刻最大差异为 0.417 ms，三轮峰值载荷最大相对差异为 0.133%。 [复测日志](out/runway/tpa55d2d1b_aea3_4908_a0a6_61f540c542c7/step.log)

## HL-20 起落架原始基线

在 MATLAB 中获取 MathWorks 示例。命令会将工程下载到当前工作区的 `models/asbhl20`。也可以传入已有工程目录。

```matlab
openExample("aeroblks_hl20/HL20ProjectWithOptionalFlightGearInterfaceExample", ...
    WorkDir=fullfile(pwd,"models"))
result = run_hl20_example();
```

来自 `asbhl20vehicle` 的 `LandingGear GroundReaction` 同时计算左主轮、右主轮和前轮。测试模型包含官方子系统的局部副本，由总线适配块连接八个输入及五个输出。采样配置作用于局部副本。求解器和基准步长 `1/120 s` 来自官方工程。SIL 适配模型用该步长采样输入和输出。在同一组测试中，脚本也会独立运行保留原采样语义的 Simulink 接口，并将其结果与编译后的 C 逐样本比较。输入依次为地面高程、放轮命令、刹车量、飞行器高度、姿态角、方向余弦矩阵、速度和角速度。输出为力与力矩 `FM`、轮载状态 `WOW`、压缩量 `GearCmprs`、轮速 `WheelSpeed` 和起落架位置 `GearPos`。

六组激励包括空中收放、平姿接地有／无刹车、带坡度接地有／无侧滑，以及低速滑跑与倒滚。坡度模型检查部分轮组先接地和压缩差异。官方模型的轮胎切向力通道增益为零，两个成对试验确认接地时改变刹车或侧滑输入，力和力矩仍与对应对照一致。低速激励跨越车轮局部速度的正、零、负区间，用于补充判定覆盖。

可单独运行保留原采样语义的 Simulink 参考模型。

```matlab
reference = run_hl20_example(ReferenceOnly=true);
```

## 转换其他模型

```matlab
export = simulink_to_c("component.slx", "out");
case1 = struct("Name", "nominal", "StopTime", 1.0, "Inputs", inputDataset);
verified = simulink_to_c("component.slx", "out", Cases=case1, ...
    AbsTol=1e-10, RelTol=1e-9);
```

`Inputs` 是按根输入端口顺序排列的 `Simulink.SimulationData.Dataset`。多个 `In Bus Element` 块共享一个根输入端口时，给这个端口传一个包含各元素的总线。没有根输入的模型传入空 Dataset。验证接受固定大小的 timeseries 输出及由 timeseries 组成的总线输出。`Coverage=false` 可以仅做等价性比较。

每次运行写入独立目录 `result.RunFolder`。C 文件和接口头文件位于 `result.CodeFolder`。归档路径由 `result.Package` 返回。验证会保存普通仿真和 SIL 的原始数据、`equivalence.csv`、模型覆盖率 HTML 和 C 覆盖率 HTML。HL-20 额外输出 `original_equivalence.csv`、`hl20_scenarios.csv` 和 `hl20_responses.csv`，记录原接口对比、轮载及成对输入检查。覆盖率报告包含已执行语句或块、判定、条件和 MC/DC。

通用入口的 `Verified` 表示普通仿真与 SIL 的比较结果。`PublishResult=false` 允许上层流程暂缓发布 `result.mat`。HL-20 仅在原接口比对和场景检查全部通过后发布 `ExampleVerified=true` 的结果清单。参考模式发布 `ExampleVerified=false`，表示仅运行了参考模型。

## 调用 HL-20 的 C 接口

包含 `hl20_ground_reaction.h`。启动时调用 `hl20_ground_reaction_initialize()`。每隔 `1/120 s` 写入 `hl20_ground_reaction_U`，调用一次 `hl20_ground_reaction_step()` 并读取 `hl20_ground_reaction_Y`。结束时调用 `hl20_ground_reaction_terminate()`。矩阵 `DCM` 按列优先顺序传入。生成接口用全局结构体和模型状态，适用于单实例。

## 测试

```matlab
assertSuccess(runtests("tests/test_compare_sample_values.m"))
assertSuccess(runtests("tests"))
```

完整测试包含 C 生成、SIL 和覆盖率集成测试。

## 本次验证结果

六个场景各验证 721 个采样点，原接口与 C 的最大浮点绝对差为 `5.43e-9`。独立 GCC 编译交付的 ZIP 并回放同一组输入，六个场景全部通过。MATLAB 自动测试全部 10 项通过。生成主 C 文件的判定覆盖为 83/106，MC/DC 为 0/3，相关目标保留在工具报告中。

- [HTML 工程回顾与代码审查](hl20_review.html)
- [C 源码 ZIP](out/hl20/tp6d62ca25_baa1_4d69_a22c_f1ece195ee86/hl20_ground_reaction_c.zip)
- [最终清单](out/hl20/tp6d62ca25_baa1_4d69_a22c_f1ece195ee86/result.mat) · [原接口对比](out/hl20/tp6d62ca25_baa1_4d69_a22c_f1ece195ee86/original_equivalence.csv) · [场景检查](out/hl20/tp6d62ca25_baa1_4d69_a22c_f1ece195ee86/hl20_scenarios.csv) · [成对试验数据](out/hl20/tp6d62ca25_baa1_4d69_a22c_f1ece195ee86/hl20_responses.csv)
- [模型覆盖率](out/hl20/tp6d62ca25_baa1_4d69_a22c_f1ece195ee86/model_coverage.html) · [C 覆盖率](out/hl20/tp6d62ca25_baa1_4d69_a22c_f1ece195ee86/code_coverage.html) · [GCC 回放日志](out/hl20/tp6d62ca25_baa1_4d69_a22c_f1ece195ee86/native_archive/audit.log) · [自动测试日志](out/hl20_fixes_tests.log)
# hl-20
# hl-20
