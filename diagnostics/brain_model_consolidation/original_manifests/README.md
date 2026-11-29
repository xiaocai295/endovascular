# 原始参考路径 manifest（升级前）记录

2026-11-24 将参考路径 manifest 升级为 `reference_path_manifest_v2`。

- `brain_stitched_manifest_v1.json`：升级前的**逐字节原始文件**（SHA256 `52d8051b…`）。
- `brain_wire_only_train` / `brain_wire_only_val` / `brain_feasible` 三份 manifest 为原地升级；
  升级前字节未单独保留，但原始 SHA256 已由上一轮资产清单记录：

| 文件 | 升级前 SHA256（来自 brain_geometry_baseline/existing_asset_inventory.csv） |
|---|---|
| `data/ica_paths/brain_wire_only_train/manifest.json` | `35f6beca15f434a014938d3bc0150d2d4163bf376f1df83746d7d17678cfc7f2` |
| `data/ica_paths/brain_wire_only_val/manifest.json` | `1ae6aa779747730fcf141e83ef7bf2b492179c5ac0e5db29fe93503d3a95964d` |
| `data/ica_paths/brain_feasible/manifest.json` | `a3997e32808d2c443e21cc4eaf59d6b5c7498f5aaeff3ce78a4c40b0b90ccf5b` |

v2 升级只增加字段并把 `out` 改为相对路径，不修改任何路径文件本体；所有路径文件的 SHA256
记录在 v2 manifest 中并逐条校验。
