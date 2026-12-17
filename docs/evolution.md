# 小车上的 64 个工程问题

[交互版](https://ev-instinct.github.io/instinct-robotics-console/robot/#cases) · [实测曲线](https://ev-instinct.github.io/instinct-robotics-console/robot/#lab) · [文件差异](https://ev-instinct.github.io/instinct-robotics-console/robot/#diff)

[建图](#建图) · [控制台](#控制台) · [感知](#感知) · [导航](#导航) · [控制](#控制) · [平台](#平台) · [语音](#语音) · [运维](#运维)

实测包含台架、录屏和浏览器模拟。源码表示已核对实现，离线表示模型推算或测试。多条记录可能来自同一次实验。

## 建图

**[雷达有数据，为什么地图是空的？](https://ev-instinct.github.io/instinct-robotics-console/robot/#R13)**　实测

- 我的判断　扫描时间比最新坐标变换快了 2～20 ms，建图节点找不到对应位姿。
- 我怎么改　我把扫描时间基准前移半个周期。实车静止时恢复出图，扫描 10 Hz，地图约 0.7 Hz。

**[文件齐全，为什么续建还会崩溃？](https://ev-instinct.github.io/instinct-robotics-console/robot/#R50)**　实测

- 我的判断　位姿图存在，也可能没有连接各个位姿的约束。
- 我怎么改　我在加载前检查约束。无约束样图被拦截，含 40 条约束的旧图成功加载并退出。

**[地图保存成功，却缺少续建数据](https://ev-instinct.github.io/instinct-robotics-console/robot/#R17)**　实测

- 我的判断　能看到栅格图，不代表位姿图也写入了。
- 我怎么改　我分开检查两类文件，增加重试和缺失提示。复测一次保存齐全 4 份文件。

**[建图第一帧就崩溃](https://ev-instinct.github.io/instinct-robotics-console/robot/#R11)**　实测

- 我的判断　Karto 搜索窗口有 45 个区间，采样点没有正中心。
- 我怎么改　我把窗口从 0.45 调到 0.50 m，得到 51 个采样点。配合回环修正，首帧不再崩溃。

**[回环搜索步长除不尽](https://ev-instinct.github.io/instinct-robotics-console/robot/#R12)**　实测

- 我的判断　回环搜索和地图栅格可以使用不同的分辨率。
- 我怎么改　我将 8 m 窗口的步长改为 0.05 m，得到 161 个采样点，地图仍保留 3 cm 栅格。

**[10 Hz 的雷达怎么变成了 58 Hz？](https://ev-instinct.github.io/instinct-robotics-console/robot/#R14)**　实测

- 我的判断　输出接近输入的整数倍，我怀疑同一帧被重复发布。
- 我怎么改　我逐个核对发布者，清理残留进程后复测约 10 Hz。

**[关键帧更新太密](https://ev-instinct.github.io/instinct-robotics-console/robot/#R15)**　实测

- 我的判断　静止时没必要频繁加入相似扫描。
- 我怎么改　我把距离和角度阈值调到 0.25 m、0.25 rad，变换周期调到 50 ms。静态地图约 0.5 Hz。

**[只用激光，为什么还跑深度融合？](https://ev-instinct.github.io/instinct-robotics-console/robot/#R16)**　实测

- 我的判断　不需要的节点会增加排障变量。
- 我怎么改　我将深度融合改为可选。纯激光模式下融合进程未启动，地图仍能发布。


## 控制台

**[车没动，雷达里的墙为什么在闪？](https://ev-instinct.github.io/instinct-robotics-console/robot/#R61)**　实测

- 我的判断　每圈采样位置略有不同，整屏重绘会放大跳动。
- 我怎么改　我改用 SVG 分层绘制，静止时匹配邻近点。两段静止录屏共 1,343 帧，0 帧触发画面异常阈值。

**[断线后旧面板会不会仍可操作？](https://ev-instinct.github.io/instinct-robotics-console/robot/#R55)**　实测

- 我的判断　历史画面不能证明实时连接正常。
- 我怎么改　我让面板随连接状态撤下和恢复。浏览器模拟两类异常各 5 轮，期间 0 次 POST。

**[调速时终端文字错位](https://ev-instinct.github.io/instinct-robotics-console/robot/#R07)**　源码

- 我的判断　原始终端模式下，换行不会自动回到行首。
- 我怎么改　我修正换行，分别显示线速度和角速度及其单位。

**[二维地图看不出障碍高度](https://ev-instinct.github.io/instinct-robotics-console/robot/#R40)**　源码

- 我的判断　三维点的位置和颜色可以补足平面信息。
- 我怎么改　我增加点云查看器，显示三维坐标与颜色，并支持一键重置视角。

**[ROS 图有连线，消息真的到了吗？](https://ev-instinct.github.io/instinct-robotics-console/robot/#R56)**　实测

- 我的判断　订阅关系不能证明正在接收数据。
- 我怎么改　我并列显示发布者、订阅者、频率和样本年龄，核对导出与实时实例一致。

**[多点巡航中，如何知道当前去哪？](https://ev-instinct.github.io/instinct-robotics-console/robot/#R57)**　源码

- 我的判断　单个导航目标看不出整条路线的进度。
- 我怎么改　我记录当前航点、循环状态和目标编号，并提供取消入口。

**[桌面快捷方式打开的是正确版本吗？](https://ev-instinct.github.io/instinct-robotics-console/robot/#R59)**　实测

- 我的判断　网页能打开，不代表桌面程序接到了车上数据。
- 我怎么改　我从快捷方式启动并核对实例，读到一帧 215 个雷达点和锁定状态。

**[键盘和摇杆如何统一松手行为？](https://ev-instinct.github.io/instinct-robotics-console/robot/#R60)**　源码

- 我的判断　不同输入设备都可能因失焦丢失释放事件。
- 我怎么改　我让两种输入共用释放逻辑，切到后台或窗口失焦时清空输入。

**[切换地图时旧画布会保留多久？](https://ev-instinct.github.io/instinct-robotics-console/robot/#R62)**　复核中

- 我的判断　地图版本相同，数据也可能来自不同会话。
- 我怎么改　我加入来源和几何校验。数据层 10 项通过，界面清图顺序仍有 1 项失败。


## 感知

**[位姿在刷新，轮速反馈在哪里？](https://ev-instinct.github.io/instinct-robotics-console/robot/#R45)**　实测

- 我的判断　融合估计可以持续输出，必须单独检查底盘数据。
- 我怎么改　我同时订阅 5 路话题。12 秒内融合里程计 360 帧，原始里程计 0 帧，界面分开显示。

**[换用 C++ 后如何校验 IMU 数据？](https://ev-instinct.github.io/instinct-robotics-console/robot/#R08)**　源码

- 我的判断　新旧节点必须对同一帧给出一致的校验结果。
- 我怎么改　我保留原 Python 驱动的 CRC16 规则，在 C++ 节点解析串口帧。

**[相机识别了目标，机器人怎么知道它在哪？](https://ev-instinct.github.io/instinct-robotics-console/robot/#R09)**　源码

- 我的判断　二维检测框缺少距离和车体方向。
- 我怎么改　我读取目标区域深度，用相机内参反投影，再用 TF 转到目标坐标系。

**[深度障碍会改变原始地图吗？](https://ev-instinct.github.io/instinct-robotics-console/robot/#R10)**　源码

- 我的判断　保留原图才方便定位新增障碍的来源。
- 我怎么改　我将深度处理与融合拆开，分别输出原图和融合图。

**[扫描里有零星跳点](https://ev-instinct.github.io/instinct-robotics-console/robot/#R18)**　源码

- 我的判断　孤立回波与相邻射线的距离差很大。
- 我怎么改　我在 C++ 节点检查单束、双束孤点，默认距离跳变阈值为 0.18 m。

**[转弯时扫描轮廓容易错位](https://ev-instinct.github.io/instinct-robotics-console/robot/#R19)**　源码

- 我的判断　同一圈扫描发生在不同时间，过期的角速度也会引入误差。
- 我怎么改　我统一扫描束数，只在 IMU 样本年龄小于 250 ms 且转速超过阈值时做旋转补偿。

**[深度图里哪些点可能挡住车？](https://ev-instinct.github.io/instinct-robotics-console/robot/#R20)**　源码

- 我的判断　像素高度和离地高度是两回事。
- 我怎么改　我转到车体坐标，筛选高度 0.06～0.70 m 的点，按 5 cm 体素聚合。

**[不同来源的位姿怎么比较？](https://ev-instinct.github.io/instinct-robotics-console/robot/#R29)**　源码

- 我的判断　绝对坐标起点不同，直接相减容易误判。
- 我怎么改　我分别记录里程计、TF 和 IMU 初值，对比增量，缺少数据时显示等待。

**[轮速缺失时如何独立观察位移？](https://ev-instinct.github.io/instinct-robotics-console/robot/#R32)**　源码

- 我的判断　连续两帧激光扫描也能提供相对位移估计。
- 我怎么改　我集成开源 RF2O，分开观察激光、融合和底盘原始里程计。

**[传感器断更，定位还会继续输出吗？](https://ev-instinct.github.io/instinct-robotics-console/robot/#R63)**　离线

- 我的判断　进程活着，不代表输入还新鲜。
- 我怎么改　我在离线候选中分别设置 IMU 300 ms、激光里程计 350 ms 的时限，47 项测试通过。

**[航向越过 ±π 时为什么会跳变？](https://ev-instinct.github.io/instinct-robotics-console/robot/#R64)**　离线

- 我的判断　直接插值可能沿长弧绕行。
- 我怎么改　我改用最短角差插值。20 秒合成轨迹输出 200 次，最大位置误差约 27.9 mm。


## 导航

**[规划器认为能走，为什么控制层判停？](https://ev-instinct.github.io/instinct-robotics-console/robot/#R25)**　离线

- 我的判断　按 0.12 m/s 计算，规划只看前方 0.144 m，判停范围却达 0.311 m。
- 我怎么改　我把候选前视时间从 1.2 调到 3 秒，模型覆盖 0.360 m。未测实际制动距离。

**[定位配置的量程超过雷达能力](https://ev-instinct.github.io/instinct-robotics-console/robot/#R21)**　离线

- 我的判断　超出有效量程的读数会影响匹配。
- 我怎么改　我在候选配置中把 AMCL 最大量程从 10 调到 8 m，变换容差从 1 调到 0.5 s。

**[斜向移动为什么会被限速？](https://ev-instinct.github.io/instinct-robotics-console/robot/#R22)**　离线

- 我的判断　两个方向单独合规，合速度仍可能超限。
- 我怎么改　我按向量合成重算参数，候选合速度从 0.215 降到 0.195 m/s。

**[一个近距点为什么能让车停住？](https://ev-instinct.github.io/instinct-robotics-console/robot/#R24)**　离线

- 我的判断　同一个点可能同时落入规划足迹和判停区。
- 我怎么改　我用 0.15 m 合成回波复现判停，对比过滤前后结果。整组几何验证通过 74 条断言。

**[导航恢复反复等待超时](https://ev-instinct.github.io/instinct-robotics-console/robot/#R26)**　离线

- 我的判断　如果护栏拦住旋转和后退，重复发送相同动作仍会超时。
- 我怎么改　我在候选行为树里先清理局部和全局代价地图，再等待 1 秒，重试从 4 次改为 2 次。

**[遇障后连新目标也选不了](https://ev-instinct.github.io/instinct-robotics-console/robot/#R27)**　离线

- 我的判断　接受新目标和允许车辆移动是两项判断。
- 我怎么改　我在候选逻辑中拆开检查，保留急停和定位未就绪时的限制。

**[探索时下一个目标选在哪？](https://ev-instinct.github.io/instinct-robotics-console/robot/#R33)**　源码

- 我的判断　未知区域的边缘值得探索，但候选点要避开已知障碍。
- 我怎么改　我提取自由区与未知区交界，聚类后排除障碍邻域和黑名单内的点。

**[切换地图时会不会选错航点？](https://ev-instinct.github.io/instinct-robotics-console/robot/#R51)**　实测

- 我的判断　同名航点可能属于不同地图。
- 我怎么改　我按地图标识隔离航点，实车验证增查改删，跨图隔离在本地测试。

**[加载了地图就能导航吗？](https://ev-instinct.github.io/instinct-robotics-console/robot/#R52)**　实测

- 我的判断　位姿可能仍在里程计坐标系里。
- 我怎么改　我同时检查地图版本和位姿坐标系。该次加载后仍为 odom，只记录加载成功。


## 控制

**[松开摇杆，服务端为什么没反应？](https://ev-instinct.github.io/instinct-robotics-console/robot/#R31)**　源码

- 我的判断　前端发了 stop，接收器只处理 teleop 等消息。
- 我怎么改　我改发全零遥控指令，松手、切页或失焦时同步停止定时发送。

**[按下前进后，两路指令有何不同？](https://ev-instinct.github.io/instinct-robotics-console/robot/#R53)**　实测

- 我的判断　界面输入和最终发往底盘的指令可能不同。
- 我怎么改　我在架空点动时采了 15 组数据，输入和输出峰值分别为 0.080、0.022 m/s，末 13 组均为零。

**[麦轮斜移和原地转向容易混淆](https://ev-instinct.github.io/instinct-robotics-console/robot/#R05)**　源码

- 我的判断　两种动作需要独立的按键。
- 我怎么改　我设计了 8 种动作，前后、四向斜移和左右自旋。

**[松键后仍处理旧指令](https://ev-instinct.github.io/instinct-robotics-console/robot/#R06)**　源码

- 我的判断　终端缓冲和发布队列都可能积压输入。
- 我怎么改　我清理旧按键，把队列深度设为 1，输入超时设为 120 ms。实际停车时间另测。

**[原地旋转也可能碰到角点](https://ev-instinct.github.io/instinct-robotics-console/robot/#R23)**　离线

- 我的判断　只看当前车身轮廓会漏掉转弯扫过的区域。
- 我怎么改　我把候选算法的路径采样从 9 步加到 17 步，分方向计算余量。

**[切换模式时心跳中断](https://ev-instinct.github.io/instinct-robotics-console/robot/#R28)**　离线

- 我的判断　业务操作可能持锁 5 秒，心跳超时只有 0.45 秒。
- 我怎么改　我在候选代码中将心跳与零速发布移到业务锁外。

**[急停时导航目标还在等待受理](https://ev-instinct.github.io/instinct-robotics-console/robot/#R43)**　离线

- 我的判断　取消请求发出后，旧目标仍可能迟到。
- 我怎么改　我保留任务直到收到最终状态。含延迟受理在内的 11 项隔离测试通过。

**[指令为零就说明车轮停了吗？](https://ev-instinct.github.io/instinct-robotics-console/robot/#R44)**　实测

- 我的判断　速度指令和轮速反馈来自不同环节。
- 我怎么改　我同步检查两路数据。两轮各 11 条指令全零，但原始里程计无发布者，无法确认停轮。

**[障碍到底挡住了哪个方向？](https://ev-instinct.github.io/instinct-robotics-console/robot/#R46)**　离线

- 我的判断　环绕车身的最小距离没有方向信息。
- 我怎么改　我按车身轮廓分别计算四向净距。离线测试 6 项通过，1 项依赖 ROS 库而跳过。

**[锁停后是否还发出非零指令？](https://ev-instinct.github.io/instinct-robotics-console/robot/#R49)**　实测

- 我的判断　只看一帧可能错过短暂输出。
- 我怎么改　我连续观察 24 秒，确认只有 1 个发布者，采到的 41 帧速度指令全为零。

**[定距任务为什么没有执行？](https://ev-instinct.github.io/instinct-robotics-console/robot/#R54)**　实测

- 我的判断　请求已提交，仍可能缺少运动放行条件。
- 我怎么改　我先读取预检状态。0.5 m 请求因锁定未下发，不能计算位移误差。


## 平台

**[底盘拒绝启动参数](https://ev-instinct.github.io/instinct-robotics-console/robot/#R02)**　源码

- 我的判断　上位机文档和实时端的接口版本不同。
- 我怎么改　我对照源码保留两个 UDP 参数，把 Linux 通信域统一到 Domain 0。

**[底盘没响应，该查哪一端？](https://ev-instinct.github.io/instinct-robotics-console/robot/#R01)**　源码

- 我的判断　同一颗芯片上跑着两个系统，故障可能出在不同层。
- 我怎么改　我按职责拆开排查，Linux 侧看 ROS 消息，实时端看驱动初始化，另查供电。

**[识别到串口，底盘就绪了吗？](https://ev-instinct.github.io/instinct-robotics-console/robot/#R03)**　源码

- 我的判断　串口可见只能证明设备已接入。
- 我怎么改　我把启动拆成串口、通信代理、底盘初始化三项检查。

**[每次开机都要手动起服务](https://ev-instinct.github.io/instinct-robotics-console/robot/#R04)**　源码

- 我的判断　设备枚举和服务启动有先后顺序。
- 我怎么改　我用 systemd 编排启动，预留 5 秒等待设备，并让通信代理持续运行。


## 语音

**[语音能听懂，却不回答](https://ev-instinct.github.io/instinct-robotics-console/robot/#R30)**　实测

- 我的判断　识别、模型和合成需要分段检查。
- 我怎么改　我分段接通服务。单次自检中识别 462 ms、模型 513 ms、合成 971 ms。

**[机器人把自己的播报当成新指令](https://ev-instinct.github.io/instinct-robotics-console/robot/#R47)**　源码

- 我的判断　播放和监听重叠可能造成声音回灌。
- 我怎么改　我错开监听与播报，保留手动打断，并按任务编号更新确认卡片。

**[连续追问如何得到当前状态？](https://ev-instinct.github.io/instinct-robotics-console/robot/#R48)**　离线

- 我的判断　方向、距离和任务进度都需要实时数据。
- 我怎么改　我拆分本地查询和任务状态读取，缺少数据时明确提示。语音测试 19 项通过。


## 运维

**[能打开首页，就能读取详细遥测吗？](https://ev-instinct.github.io/instinct-robotics-console/robot/#R41)**　实测

- 我的判断　基础连通性和详细数据权限应分开。
- 我怎么改　我统一 HTTP 与 WebSocket 会话校验。两轮匿名详细诊断均被拒，匿名遥测返回 403。

**[维护后如何知道服务变了什么？](https://ev-instinct.github.io/instinct-robotics-console/robot/#R34)**　源码

- 我的判断　只看最后一份进程列表很难定位变化。
- 我怎么改　我记录每次操作，对照前后服务状态、资源指标与日志。

**[模型给出的操作建议能直接用吗？](https://ev-instinct.github.io/instinct-robotics-console/robot/#R35)**　源码

- 我的判断　模型输出可能超出当前能执行的动作范围。
- 我怎么改　我用白名单筛选动作，无法解析时回退到规则建议，执行结果单独核对。

**[界面有数字，数据还在更新吗？](https://ev-instinct.github.io/instinct-robotics-console/robot/#R36)**　离线

- 我的判断　最后一帧会留在界面上，必须同时看样本年龄。
- 我怎么改　我按消息间隔估算频率。模拟扫描停更后，显示从 10 Hz 变为过期、0 Hz。

**[反复刷新会重复查询设备](https://ev-instinct.github.io/instinct-robotics-console/robot/#R37)**　离线

- 我的判断　短时间内相同探测结果可以复用。
- 我怎么改　我加入 2 秒缓存，测试确认缓存期内没有新增调用，过期后重新查询。

**[一串告警，哪个最先出现？](https://ev-instinct.github.io/instinct-robotics-console/robot/#R38)**　离线

- 我的判断　当前状态看不出故障先后。
- 我怎么改　我记录状态时间线，用两份模拟快照回放，定位到最先报错的串口层。

**[提交维护请求等于执行成功吗？](https://ev-instinct.github.io/instinct-robotics-console/robot/#R39)**　离线

- 我的判断　拒绝、待确认和完成需要分别反馈。
- 我怎么改　我用事件流展示进度，离线覆盖拒绝、待确认、已执行 3 种结果。

**[切换模式时可能误停其他任务](https://ev-instinct.github.io/instinct-robotics-console/robot/#R42)**　实测

- 我的判断　按进程名匹配会把同名程序一起选中。
- 我怎么改　我记录每次启动的进程组。两轮 Linux 测试中，独立进程都继续运行。

**[切换网络后失联怎么办？](https://ev-instinct.github.io/instinct-robotics-console/robot/#R58)**　源码

- 我的判断　网络配置生效时，当前连接可能中断。
- 我怎么改　我用网络检查点保留确认和回退路径。尚未实车切网。


<details><summary>代码比较范围</summary>

按相对路径和拆行后的字节内容比较，使用 Python difflib.SequenceMatcher(autojunk=False)。选取 py、sh、cpp、hpp、c、h、yaml、xml、ts、tsx、css、mjs、urdf、service、rules，车端归档限 src、config、scripts、tests。排除构建、缓存、备份、Astra 相机依赖等。重命名可能拆成移出与新增。V3 field 是独立分支，未拼入 src 统计。行差包括注释和格式，不能衡量个人工作量。历史对话仅用于定位证据，重复记录、助手建议和没有依据的提升比例不作实测结果。


</details>
