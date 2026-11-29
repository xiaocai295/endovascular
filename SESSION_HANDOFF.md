# 会话交接文档（2026-11-07）

> 用途：在**新对话**里继续当前项目工作。新会话的助手应先读本文档 + 相关文件，再继续。

---

## 一、项目概况

- **项目**：脑血管介入导航强化学习训练，根目录 `/data1/wangtao/lerobot_training/endovascular`
- **技术栈**：SOFA 物理仿真（`SOFA_v23.06.00_Linux` + BeamAdapter 插件）+ `eve_rl`（SAC）+ `eve_bench`（环境）+ LTTO/CA-DFR 路径规划
- **任务**：脑血管机械取栓，双器械导航（导丝 mic_guide + 导管 mic_cath，coaxial 串行）
- **核心目标**：提升导航成功率（当前历史最佳 **35.7%**）

---

## 二、当前训练状态（最重要）

### 正在跑的 run
- **run 名**：`mt_cerebral_path_smoothed_fast`（快速验证 run）
- **主进程 PID**：`2899883`（用 `setsid` 启动，PPID=1，已脱离工具 job，不会被 3 小时生命周期回收）
- **run 目录**：
  `/data1/wangtao/lerobot_training/endovascular/results/mt_cerebral/2026-11-06_231754_mt_cerebral_path_smoothed_fast`
- **启动命令参数**：
  ```
  python repositories/stEVE_training/training_scripts/MechanicalThrombectomy_train.py \
    -d cuda:0 -nw 80 --name mt_cerebral_path_smoothed_fast \
    --path-manifest data/ica_paths/brain/manifest.json \
    --reward-mode path --worker-finish-timeout 2400 \
    --heatup-steps 50000 --eval-every 25000 --train-steps 500000
  ```
  （`cuda:0` 对应当前 `CUDA_VISIBLE_DEVICES=2`，即物理卡 2）

### 进度（截至 2026-11-07 15:55）
- **steps**：226168 / 500000（约 45%）
- **已跑时长**：约 17 小时
- **健康**：进程稳定、无 OOM、无线程泄漏、无崩溃（wg 244 spawn，主进程 nlwp≈211，SOFA 总内存 ~190G / 可用 ~836G）

### 成功率序列（10 次 eval，未能收敛）
```
0 → 0 → 26.5 → 11.2 → 24.5 → 2.0 → 11.2 → 8.2 → 11.2 → 18.4 (%)
```
- 最新：**18.4%**（steps 226168）
- 峰值：26.5%（第 3 次），**始终未破历史 best 35.7%**
- 结论：成功率低位震荡，未见单调上升 = 未收敛

---

## 三、关键文件路径

| 用途 | 路径 |
|---|---|
| 训练主脚本 | `endovascular/repositories/stEVE_training/training_scripts/MechanicalThrombectomy_train.py` |
| 环境激活 | `endovascular/activate.sh`（venv 已改中性名 rl_sim） |
| 虚拟环境 | `/data1/wangtao/envs/rl_sim`（中性名，隐私，已修复 shebang） |
| 参考路径 manifest | `endovascular/data/ica_paths/brain/manifest.json`（44 条：29 ok / 14 fail / 1 skip） |
| **已修改**：路径加载 | `endovascular/repositories/stEVE_bench/eve_bench/pathfinder.py`（切 smoothed、无 fallback） |
| 健康监控脚本 | `/tmp/mt_health_monitor.sh`（setsid 后台，每 5min 快照） |
| 健康日志 | `/tmp/mt_fast_health.log` |
| 训练主日志 | `<run目录>/main.log`（用 `strings` 读，grep `Quality` / `steps total`） |
| 项目 memory | `/home/wangtao/.trae-cn/memory/projects/-data1-wangtao-lerobot-training--p2-dd613aebf2ba3619c13b/project_memory.md` |

---

## 四、本轮已完成的改动与结论

1. **根因修复：raw vs smoothed 路径错位**
   - 导航原本读 manifest 的 `out` 字段（raw `.npy`，曲率 κ_p95 中位数 1.60，18/30 超物理上限 1.5），而物理校验实际用 `_smoothed.npy`（κ_p95 全 ≤1.36）。
   - 已在 `pathfinder.py` 把路径加载切到 `_smoothed.npy`，且**无 fallback**（缺文件直接 raise）。
   - 29 条 ok 路径的 smoothed 文件已验证全部存在、点距 0.1mm、无回头、无 NaN、曲率达标。

2. **环境改名（隐私）**
   - venv 从 `endovascular/.venv` 复制到 `/data1/wangtao/envs/rl_sim`，避免 nvidia-smi 暴露"血管介入/endovascular"字样。
   - `activate.sh` 已指向 `rl_sim`。

3. **飞书推送已废弃**：用户最终决定不用飞书通知，改回"直接问进度"。之前的飞书应用配置（本地 `~/.lark-cli/config.json` + 云端 app）未注销，保留无害。

4. **重要教训（本轮验证）**：切 smoothed 路径后成功率仍没跑过 raw 路径的历史 35.7%，说明**路径曲率不是成功率低的唯一瓶颈**（印证 memory 里"PathProgress 与成功率不等价"）。

---

## 五、服务器选购结论（已确定）

**核心认知：本项目是 CPU + 内存密集型，不是 GPU 密集型。**

| 资源 | 需求 |
|---|---|
| 内存 | SOFA worker 每个 ~2.3GB，80 worker ≈ 189GB |
| CPU | 每 worker 单线程仿真，吃单核主频 |
| GPU | 仅 SAC 网络更新（很小），6GB 显存就够 |

**选定的腾讯云规格**：
- **标准型 SA9.16XLARGE128**（64 核 / 128G，AMD EPYC Turin 3.4GHz，**8.17 元/小时**，库存充足）
- 计费 **按量计费**（跑完即删）
- 配套：Ubuntu Server 22.04 LTS + 系统盘 50G + 数据盘 200~300G + 公网带宽 5~10Mbps
- 训练命令：`--n_worker 50`（128G 内存约跑 50 worker）

**避坑**（已踩过）：
- ❌ 不要选「内存型 M 系列」（1 核 : 8G 高内存比，128 核配 940G 内存，45 元/小时浪费）
- ❌ 不要选「标准型 S9」（Intel Sierra Forest 是 E-core，2.7GHz 低主频，跑单线程仿真慢，还更贵）
- ✅ 选「标准型 SA9」（AMD Turin 3.4GHz，性价比最高）

---

## 六、下一步待办（供新对话选择）

1. **继续跑满 fast run**（剩余约 20 小时，观察是否收敛）
2. **分析 10 次 eval 细分指标**（path_ratio / path_dev / reward 构成），定位成功率卡在哪一环（推荐）
3. **服务器到位后**：部署环境 + 正式长训练（heatup 50 万 + train 预算 500 万/2000 万）
4. **目录改名**（`endovascular` → 中性名，待训练停止后做）

---

## 七、常用监控命令（新对话可直接用）

```bash
# 进程是否存活 + 健康快照
ps -o pid,etime,rss,nlwp,stat,cmd -p 2899883
tail -6 /tmp/mt_fast_health.log

# 最新 eval + 步数
strings /data1/wangtao/lerobot_training/endovascular/results/mt_cerebral/2026-11-06_231754_mt_cerebral_path_smoothed_fast/main.log \
  | grep -E "Quality|steps total" | tail -20

# 启动环境（进入训练前先 source）
cd /data1/wangtao/lerobot_training/endovascular && source activate.sh
```