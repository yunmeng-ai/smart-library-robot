# 图书馆智能服务机器人

读者输入书名，桌面端从馆藏中查出书架位置。导航模块在 7 × 7 网格中寻找可行路径，底盘控制模块在 STM32F407 上处理轮速、编码器和保护逻辑。三个部分可以分开验证。

![纯查书模式查询星港机器人手册](docs/lookup.png)

## 五分钟体验

使用 Python 3.10 或更高版本，在仓库根目录运行以下命令。前两条即可完成无界面验证。

```bash
python -m pip install -r requirements.txt
python -m unittest discover -s tests -v
python -m pip install -r requirements-gui.txt
python main.py --lookup-only
```

打开界面后输入「请问《星港机器人手册》在哪里？」。预期结果为「科技区 1排1架（1，1）」。仓库提供 12 条虚构书目和 49 个模拟标签，不含现场读卡记录、真实馆藏、模型权重或个人凭据。

## 实现与边界

| 模块 | 实现 | 怎样验证 |
| --- | --- | --- |
| [馆藏检索](core/book_repository.py) | 提取书名、规范化、精确和模糊匹配 | 逐一查询示例书目并检查书架 |
| [路径规划](navigation/astar.py) | 四邻接 A*、曼哈顿距离、雷达更新障碍 | 固定随机种子生成 100 张地图，与独立 BFS 比对路径长度和可达性 |
| [硬件接口](hardware/) | NFC、串口、ROS 2 雷达订阅和模拟适配器 | 纯查询模式跳过硬件初始化 |
| [底盘控制](H60_RTT/applications/) | 麦克纳姆轮速度分配、PID、停机保护和协议帧 | QEMU 回放及编译期配置检查 |

[离线测试](tests/test_offline.py)还模拟了通道被遮挡再恢复的过程。从 `(3, 2)` 到 `(3, 4)` 原来需要 2 步，中间格出现障碍后需要 4 步，移除障碍后恢复为 2 步。

## 可选模块

- 默认使用 `lookup_only`。`APP_MODE=mock` 模拟串口和定位，完整助手仍可能加载向量模型或请求在线服务。可选依赖见 [requirements-ai.txt](requirements-ai.txt)。
- 在线问答通过 `SILICONFLOW_API_KEY` 读取个人配置，缺少密钥时不发送请求。离线查书无需密钥。请只向外部服务发送允许共享的内容。
- [H60_RTT](H60_RTT/) 需要 Windows 版 RT-Thread Studio、RT-Thread 4.1.1、STM32F4 支持包 0.2.3、ARM GNU 5.4.1 和 QEMU。设置 `RTT_STUDIO_HOME` 为安装目录后，在该子目录运行 `python -B build.py test`。仓库不附厂商工具链与固件镜像。

已验证桌面端离线查书、路径规划和下位机仿真。实车串口协议、接线、轮序和带载表现需要针对实际硬件单独确认。请勿把示例标签映射用于真实导航。
