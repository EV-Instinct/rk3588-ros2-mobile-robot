# 系统分工与功能改进

[交互架构图](https://ev-instinct.github.io/instinct-robotics-console/robot/#architecture) · [重点案例](https://ev-instinct.github.io/instinct-robotics-console/robot/#cases) · [数据复核](https://ev-instinct.github.io/instinct-robotics-console/robot/#lab)

| 系统层 | 已有基础 | 依赖与接口 | 个人工作 |
|---|---|---|---|
| [底盘与通信](#平台) | RK3588 虚拟化、实时端固件与电机驱动 | micro-ROS | 适配 Linux 与实时端接口，分开检查串口、通信代理和底盘初始化。 |
| [传感器与里程计](#感知) | 激光、IMU 驱动和里程计融合基础 | RF2O / TF2 | 在 C++ 中清洗扫描、处理时间基准，引入激光里程计，独立监测五路反馈。 |
| [建图与地图管理](#建图) | 厂商建图教程以 GMapping 为例 | SLAM Toolbox / Karto | 在个人 SLAM Toolbox 工程中修正搜索网格、对齐扫描时间，补齐地图保存与加载检查。 |
| [定位与规划](#导航) | 已有 Nav2、AMCL 和行为树 | Nav2 / DWB | 按车体外形估算判停范围，用恒速模型检查规划前视，设计恢复流程与候选参数。 |
| [运动控制](#控制) | 键盘遥控与独立避障层 | ROS 2 / Twist | 统一键盘与摇杆的释放处理，分路采集遥控输入和最终指令。 |
| [桌面控制台](#控制台) | 车端 ROS 话题与服务接口 | PySide6 / React | 开发 Windows 工作台，整合地图、雷达、虚拟摇杆、连接状态与诊断工具。 |
| [语音交互](#语音) | 沿用车端状态与任务接口 | 识别 / 语言模型 / 语音合成 | 接入语音服务，分开处理实时状态查询、上下文和播报回声。 |
| [诊断与运维](#运维) | 系统进程与 ROS 服务 | systemd / WebSocket | 记录故障时间线，区分基础连接和授权遥测，追踪任务拥有的进程组。 |

实测包括台架、静态录屏和浏览器故障注入。离线指模型或独立测试，源码仅表示存在实现。多条记录可能来自同一轮实验。

## 平台

| 工程问题 | 技术判断 | 实现与验证 |
|---|---|---|
| [micro-ROS 启动接口适配](https://ev-instinct.github.io/instinct-robotics-console/robot/#R02) · 源码<br>两端接口版本不一致，实时端拒绝启动。 | 实时端 UDP 分支要求 argc 为 4，多传通信域参数会被拒绝。 | 对照源码保留两个 UDP 参数，把 Linux 通信域统一到 Domain 0。 |
| [双系统职责划分](https://ev-instinct.github.io/instinct-robotics-console/robot/#R01) · 源码<br>底盘异常可能来自 Linux、实时系统或供电。 | 驱动运行在实时核，Linux 侧主要检查应用节点与通信。 | 按职责拆开排查，Linux 侧看 ROS 消息，实时端看驱动初始化，另查供电。 |
| [串口与底盘就绪检查](https://ev-instinct.github.io/instinct-robotics-console/robot/#R03) · 源码<br>USB 已识别，驱动仍可能未初始化。 | 检查 USB 之后，还需确认通信代理是否运行、驱动是否初始化。 | 把启动拆成串口、通信代理、底盘初始化三项检查。 |
| [系统启动与进程管理](https://ev-instinct.github.io/instinct-robotics-console/robot/#R04) · 源码<br>多项服务依赖设备枚举和启动顺序。 | 脚本退出时，系统服务还需要保留通信代理。 | 用 systemd 编排启动，预留 5 秒等待设备，并让通信代理持续运行。 |

## 感知

| 工程问题 | 技术判断 | 实现与验证 |
|---|---|---|
| [多源里程计独立诊断](https://ev-instinct.github.io/instinct-robotics-console/robot/#R45) · 实测<br>融合位姿持续刷新，底盘原始反馈却缺失。 | 融合估计可以持续输出，必须单独检查底盘数据。 | 同时订阅 5 路话题。12 秒内融合里程计 360 帧，原始里程计 0 帧，界面分开显示。 |
| [IMU 串口解码与 CRC 校验](https://ev-instinct.github.io/instinct-robotics-console/robot/#R08) · 源码<br>迁移到 C++ 后要保持原协议的校验规则。 | 沿用相同的校验表、初值与移位规则，才能保持帧解析兼容。 | 保留原 Python 驱动的 CRC16 规则，在 C++ 节点解析串口帧。 |
| [深度反投影与坐标变换](https://ev-instinct.github.io/instinct-robotics-console/robot/#R09) · 源码<br>二维检测框无法直接给出车体坐标。 | 需要结合目标区域深度和相机内参，才能恢复空间位置。 | 读取目标区域深度，用相机内参反投影，再用 TF 转到目标坐标系。 |
| [深度障碍分层融合](https://ev-instinct.github.io/instinct-robotics-console/robot/#R10) · 源码<br>融合障碍后难以分辨数据来源。 | 保留原图才方便定位新增障碍的来源。 | 将深度处理与融合拆开，分别输出原图和融合图。 |
| [激光孤立噪点过滤](https://ev-instinct.github.io/instinct-robotics-console/robot/#R18) · 源码<br>单束或双束突变干扰扫描。 | 孤立回波与相邻射线的距离差很大。 | 在 C++ 节点检查单束、双束孤点，默认距离跳变阈值为 0.18 m。 |
| [扫描重采样与旋转补偿](https://ev-instinct.github.io/instinct-robotics-console/robot/#R19) · 源码<br>转动过程中不同射线采样时刻不一致。 | 同一圈扫描发生在不同时间，过期的角速度也会引入误差。 | 统一扫描束数，只在 IMU 样本年龄小于 250 ms 且转速超过阈值时做旋转补偿。 |
| [深度障碍体素过滤](https://ev-instinct.github.io/instinct-robotics-console/robot/#R20) · 源码<br>深度像素无法直接判断离地高度。 | 点的高度要在车体坐标系下判断，直接使用图像行号会受相机姿态影响。 | 转到车体坐标，筛选高度 0.06～0.70 m 的点，按 5 cm 体素聚合。 |
| [多源位姿增量对照](https://ev-instinct.github.io/instinct-robotics-console/robot/#R29) · 源码<br>不同坐标起点影响位姿对比。 | 各路相对初值的增量可以独立比较位移和转角。 | 分别记录里程计、TF 和 IMU 初值，对比增量，缺少数据时显示等待。 |
| [RF2O 激光里程计集成](https://ev-instinct.github.io/instinct-robotics-console/robot/#R32) · 源码<br>轮速缺失时缺少独立的位移估计。 | 连续两帧激光扫描也能提供相对位移估计。 | 集成开源 RF2O，分开观察激光、融合和底盘原始里程计。 |
| [定位输入失效保护](https://ev-instinct.github.io/instinct-robotics-console/robot/#R63) · 离线<br>进程仍在运行，传感器却可能已停止更新。 | 数据有效性需同时考虑消息时间戳和本地接收时间。 | 在离线候选中分别设置 IMU 300 ms、激光里程计 350 ms 的时限，47 项测试通过。 |
| [跨角度边界插值](https://ev-instinct.github.io/instinct-robotics-console/robot/#R64) · 离线<br>角度经过 ±π 时线性插值可能绕远。 | 直接插值可能沿长弧绕行。 | 改用最短角差插值。20 秒合成轨迹输出 200 次，最大位置误差约 27.9 mm。 |

## 建图

| 工程问题 | 技术判断 | 实现与验证 |
|---|---|---|
| [SLAM 扫描时间对齐](https://ev-instinct.github.io/instinct-robotics-console/robot/#R13) · 实测<br>节点恢复运行后仍无地图。 | 扫描时间比最新坐标变换快了 2～20 ms，建图节点找不到对应位姿。 | 把扫描时间基准前移半个周期。实车静止时恢复出图，扫描 10 Hz，地图约 0.7 Hz。 |
| [位姿图续建预检](https://ev-instinct.github.io/instinct-robotics-console/robot/#R50) · 实测<br>样图文件完整，反序列化仍触发 Ceres 退出。 | 位姿图存在，也可能没有连接各个位姿的约束。 | 在加载前检查约束。无约束样图被拦截，含 40 条约束的旧图成功加载并退出。 |
| [地图保存完整性校验](https://ev-instinct.github.io/instinct-robotics-console/robot/#R17) · 实测<br>栅格已保存，续建文件却缺失。 | 能看到栅格图，不代表位姿图也写入了。 | 分开检查两类文件，增加重试和缺失提示。复测一次保存齐全 4 份文件。 |
| [Karto 首帧异常修复](https://ev-instinct.github.io/instinct-robotics-console/robot/#R11) · 实测<br>传感器注册后首次匹配即退出。 | Karto 搜索窗口有 45 个区间，采样点没有正中心。 | 把窗口从 0.45 调到 0.50 m，得到 51 个采样点。配合回环修正，首帧不再崩溃。 |
| [回环搜索网格修正](https://ev-instinct.github.io/instinct-robotics-console/robot/#R12) · 实测<br>回环窗口无法整除搜索步长。 | 8 m 窗口按 0.03 m 划分，无法得到整数个区间。 | 将 8 m 窗口的步长改为 0.05 m，得到 161 个采样点，地图仍保留 3 cm 栅格。 |
| [重复发布节点排查](https://ev-instinct.github.io/instinct-robotics-console/robot/#R14) · 实测<br>单雷达约 10 Hz，输出却接近 58 Hz。 | 输出接近输入的整数倍，需检查同一帧是否被重复发布。 | 逐个核对发布者，清理残留进程后复测约 10 Hz。 |
| [关键帧与变换发布参数](https://ev-instinct.github.io/instinct-robotics-console/robot/#R15) · 实测<br>静止场景内重复加入相似扫描。 | 关键帧阈值决定何时加入新观测，TF 发布周期独立控制。 | 把距离和角度阈值调到 0.25 m、0.25 rad，变换周期调到 50 ms。静态地图约 0.5 Hz。 |
| [纯激光建图模式](https://ev-instinct.github.io/instinct-robotics-console/robot/#R16) · 实测<br>纯激光模式仍启动深度融合。 | 默认启动项引入了额外的相机依赖。 | 将深度融合改为可选。纯激光模式下融合进程未启动，地图仍能发布。 |

## 导航

| 工程问题 | 技术判断 | 实现与验证 |
|---|---|---|
| [DWB 规划前视范围](https://ev-instinct.github.io/instinct-robotics-console/robot/#R25) · 离线<br>局部规划可行，控制层仍可能判停。 | 按 0.12 m/s 计算，规划只看前方 0.144 m，判停范围却达 0.311 m。 | 把候选前视时间从 1.2 调到 3 秒，模型覆盖 0.360 m。未测实际制动距离。 |
| [AMCL 量程与变换容差](https://ev-instinct.github.io/instinct-robotics-console/robot/#R21) · 离线<br>配置量程超出雷达能力。 | 超出有效量程的读数会影响匹配。 | 在候选配置中把 AMCL 最大量程从 10 调到 8 m，变换容差从 1 调到 0.5 s。 |
| [麦轮合速度约束](https://ev-instinct.github.io/instinct-robotics-console/robot/#R22) · 离线<br>两轴分别合规，斜向合速度仍超限。 | 平移速度上限约束的是两轴速度的向量模长。 | 按向量合成重算参数，候选合速度从 0.215 降到 0.195 m/s。 |
| [近距回波与轨迹判停](https://ev-instinct.github.io/instinct-robotics-console/robot/#R24) · 离线<br>单个近距点可能同时干扰规划和控制。 | 所有候选轨迹共用起点，落在起始足迹内的点会影响整组候选。 | 用 0.15 m 合成回波复现判停，对比过滤前后结果。整组几何验证通过 74 条断言。 |
| [导航恢复行为树](https://ev-instinct.github.io/instinct-robotics-console/robot/#R26) · 离线<br>被拦截的恢复动作反复超时。 | 如果护栏拦住旋转和后退，重复发送相同动作仍会超时。 | 在候选行为树里先清理局部和全局代价地图，再等待 1 秒，重试从 4 次改为 2 次。 |
| [障碍判停后的目标受理](https://ev-instinct.github.io/instinct-robotics-console/robot/#R27) · 离线<br>障碍停车后无法提交新目标。 | 接受新目标和允许车辆移动是两项判断。 | 在候选逻辑中拆开检查，保留急停和定位未就绪时的限制。 |
| [自动探索边界提取](https://ev-instinct.github.io/instinct-robotics-console/robot/#R33) · 源码<br>自动探索需要从未知边界选择候选点。 | 未知区域的边缘值得探索，但候选点要避开已知障碍。 | 提取自由区与未知区交界，聚类后排除障碍邻域和黑名单内的点。 |
| [航点跨图隔离](https://ev-instinct.github.io/instinct-robotics-console/robot/#R51) · 实测<br>不同地图可能存在同名航点。 | 仅使用点名无法唯一确定位置，索引还要包含地图标识。 | 按地图标识隔离航点，实车验证增查改删，跨图隔离在本地测试。 |
| [导航坐标系检查](https://ev-instinct.github.io/instinct-robotics-console/robot/#R52) · 实测<br>导航加载后位姿仍可能在 odom 坐标系。 | 目标位姿必须属于地图坐标系，还需检查时间与定位状态。 | 同时检查地图版本和位姿坐标系。该次加载后仍为 odom，只记录加载成功。 |

## 控制

| 工程问题 | 技术判断 | 实现与验证 |
|---|---|---|
| [遥控释放协议修正](https://ev-instinct.github.io/instinct-robotics-console/robot/#R31) · 源码<br>松开摇杆后停止消息被忽略。 | 前端发了 stop，接收器只处理 teleop 等消息。 | 改发全零遥控指令，松手、切页或失焦时同步停止定时发送。 |
| [遥控与护栏双路采样](https://ev-instinct.github.io/instinct-robotics-console/robot/#R53) · 实测<br>遥控输入与控制层输出存在差异。 | 控制层可调整速度，必须按时间配对采集输入和输出。 | 在架空点动时采了 15 组数据，输入和输出峰值分别为 0.080、0.022 m/s，末 13 组均为零。 |
| [麦轮八向遥控](https://ev-instinct.github.io/instinct-robotics-console/robot/#R05) · 源码<br>斜移和原地旋转需要不同的按键映射。 | 斜移同时改变两轴线速度，原地旋转只改变角速度。 | 设计了 8 种动作，前后、四向斜移和左右自旋。 |
| [输入缓冲与超时控制](https://ev-instinct.github.io/instinct-robotics-console/robot/#R06) · 源码<br>松手后仍可能处理旧输入。 | 终端缓冲和发布队列都可能积压输入。 | 清理旧按键，把队列深度设为 1，输入超时设为 120 ms。未测实际停车时间。 |
| [转向扫掠范围估计](https://ev-instinct.github.io/instinct-robotics-console/robot/#R23) · 离线<br>旋转时车体角点经过额外空间。 | 应沿转向轨迹采样轮廓，比较角点位置和障碍距离。 | 把候选算法的路径采样从 9 步加到 17 步，分方向计算余量。 |
| [模式切换与心跳调度](https://ev-instinct.github.io/instinct-robotics-console/robot/#R28) · 离线<br>模式切换期间出现心跳丢失。 | 业务操作可能持锁 5 秒，心跳超时只有 0.45 秒。 | 在候选代码中将心跳与零速发布移到业务锁外。 |
| [导航异步取消](https://ev-instinct.github.io/instinct-robotics-console/robot/#R43) · 离线<br>发出急停时目标可能仍待受理。 | 取消请求发出后，旧目标仍可能迟到。 | 保留任务直到收到最终状态。含延迟受理在内的 11 项隔离测试通过。 |
| [锁停状态与原始反馈](https://ev-instinct.github.io/instinct-robotics-console/robot/#R44) · 实测<br>仅看零速指令无法确认停轮。 | 速度指令和轮速反馈来自不同环节。 | 同步检查两路数据。两轮各 11 条指令全零，但原始里程计无发布者，无法确认停轮。 |
| [方向净距判定](https://ev-instinct.github.io/instinct-robotics-console/robot/#R46) · 离线<br>最小距离未体现障碍所在方向。 | 车体长宽不同，净距要从对应方向的车身边缘开始计算。 | 按车身轮廓分别计算四向净距。离线测试 6 项通过，1 项依赖 ROS 库而跳过。 |
| [锁停指令连续采样](https://ev-instinct.github.io/instinct-robotics-console/robot/#R49) · 实测<br>单个零值可能遗漏短暂的非零输出。 | 只看一帧可能错过短暂输出。 | 连续观察 24 秒，确认只有 1 个发布者，采到的 41 帧速度指令全为零。 |
| [定距任务预检](https://ev-instinct.github.io/instinct-robotics-console/robot/#R54) · 实测<br>请求定距移动时可能缺少执行条件。 | 先检查急停与断联停车验收状态，再判定是否允许发送位移。 | 先读取预检状态。0.5 m 请求因锁定未下发，不能计算位移误差。 |

## 控制台

| 工程问题 | 技术判断 | 实现与验证 |
|---|---|---|
| [静止点云显示稳定性](https://ev-instinct.github.io/instinct-robotics-console/robot/#R61) · 实测<br>静止时墙面轮廓随雷达刷新闪动。 | 每圈采样位置略有不同，整屏重绘会放大跳动。 | 改用 SVG 分层绘制，静止时匹配邻近点。两段静止录屏共 1,343 帧，0 帧触发画面异常阈值。 |
| [失联界面恢复](https://ev-instinct.github.io/instinct-robotics-console/robot/#R55) · 实测<br>中断连接后可能保留旧控制面板。 | 历史画面不能证明实时连接正常。 | 让面板随连接状态撤下和恢复。浏览器模拟两类异常各 5 轮，期间 0 次 POST。 |
| [终端调速与状态回显](https://ev-instinct.github.io/instinct-robotics-console/robot/#R07) · 源码<br>终端原始模式下状态文字错位。 | 原始终端模式下，换行不会自动回到行首。 | 修正换行，分别显示线速度和角速度及其单位。 |
| [三维点云查看器](https://ev-instinct.github.io/instinct-robotics-console/robot/#R40) · 源码<br>二维栅格无法显示高度。 | 三维点的位置和颜色可以补足平面信息。 | 增加点云查看器，显示三维坐标与颜色，并支持一键重置视角。 |
| [ROS 拓扑与样本年龄](https://ev-instinct.github.io/instinct-robotics-console/robot/#R56) · 实测<br>订阅关系无法证明消息在更新。 | 要同时检查发布端数量、样本年龄与消息频率。 | 并列显示发布者、订阅者、频率和样本年龄，核对导出与实时实例一致。 |
| [多点巡航任务状态](https://ev-instinct.github.io/instinct-robotics-console/robot/#R57) · 源码<br>单个导航目标无法展示巡航进度。 | 目标编号与序列索引共同确定执行位置。 | 记录当前航点、循环状态和目标编号，并提供取消入口。 |
| [桌面实例核对](https://ev-instinct.github.io/instinct-robotics-console/robot/#R59) · 实测<br>快捷方式可能仍指向旧实例。 | 网页能打开，不代表桌面程序接到了车上数据。 | 从快捷方式启动并核对实例，读到一帧 215 个雷达点和锁定状态。 |
| [摇杆与键盘输入释放](https://ev-instinct.github.io/instinct-robotics-console/robot/#R60) · 源码<br>失焦时容易遗漏释放事件。 | 键盘和指针事件都应在窗口失焦时终止发送。 | 让两种输入共用释放逻辑，切到后台或窗口失焦时清空输入。 |
| [地图切换与旧画布清理](https://ev-instinct.github.io/instinct-robotics-console/robot/#R62) · 复核中<br>新栅格加载期间可能保留旧画布。 | 地图版本相同，数据也可能来自不同会话。 | 加入来源和几何校验。数据层 10 项通过，界面清图顺序仍有 1 项失败。 |

## 语音

| 工程问题 | 技术判断 | 实现与验证 |
|---|---|---|
| [语音服务分段联调](https://ev-instinct.github.io/instinct-robotics-console/robot/#R30) · 实测<br>语音识别可用，合成调用被拒。 | 分别检查模型响应、音频生成和播放状态，可以缩小故障范围。 | 分段接通服务。单次自检中识别 462 ms、模型 513 ms、合成 971 ms。 |
| [语音回声与重复确认](https://ev-instinct.github.io/instinct-robotics-console/robot/#R47) · 源码<br>麦克风可能再次识别播报内容。 | 播放和监听重叠可能造成声音回灌。 | 错开监听与播报，保留手动打断，并按任务编号更新确认卡片。 |
| [连续对话状态查询](https://ev-instinct.github.io/instinct-robotics-console/robot/#R48) · 离线<br>连续追问依赖当前传感器状态。 | 方向、距离和任务进度都需要实时数据。 | 拆分本地查询和任务状态读取，缺少数据时明确提示。语音测试 19 项通过。 |

## 运维

| 工程问题 | 技术判断 | 实现与验证 |
|---|---|---|
| [遥测会话鉴权](https://ev-instinct.github.io/instinct-robotics-console/robot/#R41) · 实测<br>需要区分基础状态与详细遥测权限。 | HTTP 和 WebSocket 都需要在服务端校验同一会话。 | 统一 HTTP 与 WebSocket 会话校验。两轮匿名详细诊断均被拒，匿名遥测返回 403。 |
| [服务维护前后状态对照](https://ev-instinct.github.io/instinct-robotics-console/robot/#R34) · 源码<br>维护后的变化难以追踪。 | 需要同时保留动作前后的进程列表和服务状态。 | 记录每次操作，对照前后服务状态、资源指标与日志。 |
| [运维动作白名单](https://ev-instinct.github.io/instinct-robotics-console/robot/#R35) · 源码<br>模型可能建议当前不可用的动作。 | 执行端需要按当前权限和可用动作独立校验。 | 用白名单筛选动作，无法解析时回退到规则建议，执行结果单独核对。 |
| [话题更新频率与过期检测](https://ev-instinct.github.io/instinct-robotics-console/robot/#R36) · 离线<br>过期样本仍显示最后一个值。 | 最后一帧会留在界面上，必须同时看样本年龄。 | 按消息间隔估算频率。模拟扫描停更后，显示从 10 Hz 变为过期、0 Hz。 |
| [设备探测缓存](https://ev-instinct.github.io/instinct-robotics-console/robot/#R37) · 离线<br>频繁刷新重复查询设备。 | 短时间内相同探测结果可以复用。 | 加入 2 秒缓存，测试确认缓存期内没有新增调用，过期后重新查询。 |
| [首个故障回放](https://ev-instinct.github.io/instinct-robotics-console/robot/#R38) · 离线<br>多个层级告警难以确定先后。 | 要重建级联顺序，需要同时保留状态变化时间和首个异常层。 | 记录状态时间线，用两份模拟快照回放，定位到最先报错的串口层。 |
| [维护动作执行状态](https://ev-instinct.github.io/instinct-robotics-console/robot/#R39) · 离线<br>请求成功不代表维护已经完成。 | 拒绝、待确认和完成需要分别反馈。 | 用事件流展示进度，离线覆盖拒绝、待确认、已执行 3 种结果。 |
| [任务进程组隔离](https://ev-instinct.github.io/instinct-robotics-console/robot/#R42) · 实测<br>按名称终止进程可能误伤独立任务。 | 启动时记录的进程组能区分同名任务。 | 记录每次启动的进程组。两轮 Linux 测试中，独立进程都继续运行。 |
| [网络变更回退](https://ev-instinct.github.io/instinct-robotics-console/robot/#R58) · 源码<br>换网可能中断当前会话。 | 新配置生效前需要保存可恢复的网络状态。 | 用网络检查点保留确认和回退路径。尚未实车切网。 |

<details><summary>文件差异统计范围</summary>

按相对路径比较个人工程内的四组快照。最早的车端快照已有本地提交，无法作为纯出厂 Git 树。统计拆行后的字节内容，排除构建、缓存、备份和 Astra 相机依赖，单列 RF2O。重命名可能显示为移出和新增，行数包含格式与注释。V3 field 未并入旧版 src。

</details>
