# 仪表处理 Pipeline 全流程说明

本文档描述 `pipeline.py` 的完整处理流程（非代码层面），着重说明图像尺寸处理、图像数据流、坐标系与坐标变换、以及关键模块间的数据接口与假设。目标是提供可以用于调试、复现或在其他实现中保持兼容的详尽文档。

## 高层概览

主要步骤（按执行顺序）：

1. 仪表检测（YOLOv5）——在整图上检测仪表边界框（返回原图坐标系的矩形框）。
2. 对每个检测到的仪表执行 `process_single_gauge`：
   - 裁剪（crop）出原图中的仪表子图
   - Padding -> Resize 到统一分辨率（RESOLUTION）作为下游模型的输入
   - 关键点检测（heatmaps -> key points）
   - 几何拟合（ellipse / circle / fallback）
   - 指针分割与直线拟合 -> 求指针与表盘的交点
   - OCR（文本检测与识别）及文本坐标映射
   - 将 OCR 数字与关键点/角度匹配并拟合角度->读数的线性关系（RANSAC 可选）
   - 根据指针角度与拟合结果得到最终读数
3. 在原图上绘制每个仪表的边框和读数，输出 JSON 报告及调试图像。

```
原图 (H_orig x W_orig)
  └─(检测 boxes: x1,y1,x2,y2 in 原图坐标)
  └─ 裁剪 -> raw_crop_img (h_raw x w_raw)
       └─ pad_image_to_square -> padded_img (h_pad x w_pad) + pads (top,bottom,left,right)
            └─ resize -> cropped_resized_img (target_w x target_h) == RESOLUTION
                 ├─ keypoint / segmentation / ellipse fitting / projecting（在 RESOLUTION 坐标系）
                 └─ OCR: enhanced_img (可能上采样) -> OCR 返回的多边形先在 enhanced_img 坐标系
                      -> 反向映射到 RESOLUTION（通过除以增强缩放，再加 pad，再乘以 final 缩放）
```

## 重要全局参数与常量（影响尺寸与坐标变换）

- RESOLUTION：目标输入分辨率 (width, height)，pipeline 使用该固定尺寸（例如 (448, 448)）。所有内部关键点、椭圆拟合、针点计算与 OCR 投影都使用此坐标系作为统一参考。
- OCR_THRESHOLD：OCR 置信度阈值，低于此阈值的识别结果通常被舍弃。
- WRAP_AROUND_FIX, RANSAC 等为流程控制参数，影响零点计算与拟合方法选择。

## 图像尺寸与坐标系（详细）

涉及到的主要图像与坐标系：

- 原图 (Original Image): 尺寸 (H_orig, W_orig)。所有初始检测框均以此坐标系给出。
- raw_crop_img: 从原图按检测框裁剪得到。其左上角相对于原图的偏移为 (cx1, cy1)。尺寸 (h_raw, w_raw)。
- padded_img: 对 raw_crop_img 做 pad 使其成为正方形（不做 crop），pad 方法为 `pad_image_to_square`。返回 pad 上下左右 (pad_top, pad_bottom, pad_left, pad_right)。尺寸 (h_pad, w_pad)。
  - 如果 h_raw > w_raw：在左右加 pad；如果 w_raw > h_raw：在上下加 pad；pad 颜色为黑 (0,0,0)。
- cropped_resized_img: 将 padded_img resize 到 RESOLUTION (target_w, target_h)。默认使用三次插值（INTER_CUBIC）。尺寸 (target_h, target_w)；在本项目 RESOLUTION 两维相等（例如 448×448）。
- enhanced_img (OCR 专用): 在 OCR 前对 raw_crop_img 做增强（CLAHE、可能的上采样）。该图像可能与 raw_crop_img 的尺寸不同。增强后的尺度相对于 raw_crop_img 用 (scale_enhance_x, scale_enhance_y) 表示（可能是 2.0、1.0 等）。

注意：内部几何计算（关键点坐标、椭圆拟合、指针交点、OCR 投影坐标）统一使用 cropped_resized_img 的坐标系（即 RESOLUTION）。OCR 的初始检测是在 enhanced_img 上进行，因此需要一系列反向缩放 + pad + 再缩放到 RESOLUTION 的操作来一致化坐标。

### 关键缩放/偏移变量（计算方式）

- scale_enhance_x = w_enhanced / w_raw
- scale_enhance_y = h_enhanced / h_raw

- scale_final_x = target_w / w_pad
- scale_final_y = target_h / h_pad

坐标变换顺序示例（OCR 多边形点）:
1. OCR 给出点 in enhanced_img: p_enh = (x_e, y_e)
2. 转回 raw_crop: p_raw = (x_e / scale_enhance_x, y_e / scale_enhance_y)
3. 加上 padding 偏移得到 padded 坐标: p_pad = (p_raw_x + pad_left, p_raw_y + pad_top)
4. 缩放到 RESOLUTION（模型内部坐标）: p_model = (p_pad_x * scale_final_x, p_pad_y * scale_final_y)

对于从模型、关键点或几何运算得到的点 p_model = (x_m, y_m)，要回到原图坐标系用于可视化或标注：
1. p_pad = (x_m / scale_final_x, y_m / scale_final_y)
2. p_raw = (p_pad_x - pad_left, p_pad_y - pad_top)
3. p_orig = (p_raw_x + cx1, p_raw_y + cy1)

如果在任何一步下得到的坐标超出对应图像范围（例如 p_raw 小于 0 或大于 raw 尺寸），应视为超出裁剪区域或数值不可信，进行边界检查。

## YOLO 检测与坐标关系

- YOLOv5 对整张原图进行检测。
- 在 `YoloDetector.detect` 中，先对原图应用 `letterbox`（YOLO 内部的等比填充到模型期望的输入大小），然后将推理输出通过 `scale_coords` 映射回原图坐标系，最终返回的 `meter_boxes` 为原图坐标的 [x1,y1,x2,y2,conf]。
- 因此后续裁剪步骤（cx1,cy1,cx2,cy2）可直接使用这些坐标来从原图切出 raw_crop_img。

注意差异：YOLO 内部使用的填充（letterbox）与 `pad_image_to_square` 不冲突，但它们各自只用于不同阶段：YOLO -> 为检测服务；pad_image_to_square -> 为子图（仪表）统一到方形并保持内容完整，以便后续固定尺寸的模型（关键点/分割/拟合）使用。

## 关键点检测与热图

- 输入：cropped_resized_img（RESOLUTION）。
- `KeyPointInference.predict_heatmaps` 返回 heatmaps（通常形如 [K, H_heat, W_heat]），随后 `detect_key_points` 将 heatmaps 转换为一组关键点坐标（在 RESOLUTION 坐标系或按模型输出上采样回 RESOLUTION）。
- 关键点集合用于：
  - 提供表盘的显著定位点（start, end, 一组中间刻度点）
  - 作为 OCR 数字匹配的参考，用距离阈值（MATCH_DIST_THRESHOLD）决定某个数字是否与某关键点匹配
  - 帮助确定零点（theta_zero）——如果存在 start/end 关键点则可用它们计算，否则使用经验 fallback（底部中点）

数据形态示例：
- heatmaps -> key_points: NumKeypoints x 2（每行 [x, y]，坐标单位为像素，参照 RESOLUTION）。

## 椭圆/圆拟合（表盘几何）

- 使用从关键点提取的点云进行鲁棒拟合 `robust_fit_gauge`：
  - 首先尝试椭圆拟合（fit_ellipse + cart_to_pol），返回参数 (x0, y0, a, b, theta)（均在 RESOLUTION 坐标系中）
  - 质量检测：轴比、半轴长度相对于图像对角线、中心位置是否在合理范围
  - 不满足条件或点过少时退化为圆拟合（最小二乘或默认中心/半径）
- 这些几何参数用于：
  - 将任意点转换为极角（polar angle） relative to 表盘中心和椭圆参数（get_polar_angle）
  - 投影数字位置到表盘边界/弧线上（用于可视化）
  - 将指针直线与椭圆求交得到指针角度

注意：所有几何参数和点均在 RESOLUTION 坐标系中表示。

## 指针分割与拟合

- `segment_gauge_needle` 在 cropped_resized_img 上运行分割模型，返回针的点集合（例如 needle_mask_x, needle_mask_y）——这些点是在 RESOLUTION 坐标系内的像素索引。
- 用这些点拟合一条直线（`get_fitted_line`），并通过获得线段的 start/end（`get_start_end_line` + `cut_off_line`）来限定针的有效段。
- 通过求针线与椭圆的交点（`get_line_ellipse_point`）得到针与表盘的真实交点（若无交点则为错误）。该交点的坐标仍是在 RESOLUTION 坐标系。
- 用 `get_polar_angle` 将交点转换为角度（theta），随后通过 `AngleConverter` 转换到角度-读数的映射域。

## OCR（Detection + Recognition）与坐标映射

- OCR 引擎（PaddleOCR）在 `enhanced_img` 上运行（enhanced_img 基于 raw_crop_img，经 CLAHE 与可能的上采样），因此 OCR 输出的多边形点坐标是相对于 enhanced_img 的。
- 映射流程（详见上文缩放顺序）：
  1. 将 OCR 多边形点从 enhanced_img 坐标系缩放回 raw_crop_img（除以 scale_enhance）。
  2. 加上 pad 偏移得到 padded 图坐标。
  3. 将 padded 坐标缩放到 RESOLUTION（乘以 scale_final）。
- pipeline 里对每个 OCR item 执行上述变换后构造 `PaddleReadingAdapter`，adapter 保存：文本、置信度、polygon（在 RESOLUTION 坐标系）、center（polygon 的中心，同样在 RESOLUTION）以及尝试解析出的浮点数（number 属性）和是否为数字的 flag（is_num）。
- 这样，OCR 解析得到的数字中心可以直接与关键点集合（在 RESOLUTION）进行距离比较与匹配。

### OCR 到 RESOLUTION 的算子示例（伪公式）

给定 OCR 点 p_e = (x_e, y_e) in enhanced_img：

p_raw = (x_e / scale_enhance_x, y_e / scale_enhance_y)

p_padded = (p_raw_x + pad_left, p_raw_y + pad_top)

p_model = (p_padded_x * scale_final_x, p_padded_y * scale_final_y)

在代码中，这一步对应的是：
- 先对 box_np 做除以 scale_enhance
- 再加 pad_left/pad_top
- 再乘以 scale_final_x/scale_final_y

## 数字与角度匹配（智能拟合）

- 对通过 OCR 获取的数字（被封装为 PaddleReadingAdapter 的对象）进行筛选：
  - 必须被解析为数字（is_number() == True）且置信度 > OCR_THRESHOLD。
  - 过滤掉异常大的值（>10000）等。
- 对每个数字，优先尝试用关键点 (key_points) 做空间匹配：
  - 计算数字中心到每个关键点的欧式距离，若最小距离 < MATCH_DIST_THRESHOLD 则视为匹配到该关键点，并使用该关键点的位置来估算数字的角度 theta（基于椭圆几何）。
  - 否则直接用数字中心位置在椭圆坐标系计算 theta（未匹配集合）。
- 将 (angle, number) 对组成数组用于拟合角度->读数的线性关系。
- 如果样本足够且启用了 RANSAC，则通过 `line_fit_ransac` 进行鲁棒线性拟合以剔除外点；否则使用最小二乘 `line_fit`。
- 最终，用拟合得到的线性函数与针的角度（angle_converter.convert_angle(needle_angle)）计算读数。

## 可视化与输出

- 在单表（gauge_run_path）目录下保存多种中间结果（如 crop_raw.jpg、crop_ocr_enhanced.jpg、heatmaps、keypoints、椭圆/针点可视化）用于调试（当 `debug` 为 True 时）。
- `Plotter` 负责在 RESOLUTION 图上绘制热图、关键点、OCR 边框、投影线、拟合直线与最终读数等。
- 最终在原图上绘制检测框与读数并保存 `final_result_full.jpg`。原图绘制使用最初的检测框（原图坐标），而不是直接将在 RESOLUTION 中绘制的点逆变换再绘制（代码中主要绘制框与数值文本）；如果需要在原图层面标注针交点或 OCR 框，也可按上文给出的反向映射公式将 RESOLUTION 坐标转换回原图坐标进行绘制。
- 输出 JSON：`readings.json`（每个仪表的读数、box、metrics 等）、`result.json`（单个仪表运行结果）、`errors.json`（若有错误）以及 `result_full.json`（当 eval_mode=True 时包含大量中间数据）。

## 错误处理与边界情况

常见的失败模式与处理方式：

- 裁剪为空（raw_crop_img.size == 0）→ 直接返回 Crop_Error
- 关键点检测失败或返回不完整 → 退到 fallback 的零点计算（底部中点）或终止并记录错误
- 椭圆/圆拟合失败 → 使用默认中心/半径的圆拟合结果作为退化情况
- 分割模型异常或分割后找不到针的交点 → 返回 Geometry_Error / Segmentation_Error
- OCR 数字不足（< 2）→ 返回 OCR_Error
- 线性拟合失败（异常或样本不足）→ 返回 Fit_Error

对于每种错误，pipeline 会将错误信息写入该仪表目录下的 `errors.json`，并在全局结果中以 `all_errors.json` 汇总。

## 注意的实现细节与陷阱（工程提示）

1. 坐标系一致性：
   - pipeline 内部几乎所有几何运算均在 `cropped_resized_img`（RESOLUTION）坐标系中完成。必须保证所有来自不同模型（关键点、分割、OCR）的坐标被正确地映射到该统一坐标系后才能进行联合计算。
2. 插值与小尺寸放大会改变几何特征：
   - OCR 在小文本上通常先做上采样（代码里会在增强中对小图片进行 2x 放大），这会影响 OCR 返回坐标，需要精确保存 scale_enhance_* 值并按顺序逆向映射。
3. Padding 的奇偶问题：
   - `pad_image_to_square` 在计算左右/上下 pad 时对差值采用了整除与余数的拆分（left/right = delta//2 and delta-delta//2）。因此 pad_left 与 pad_right 可能不对称，必须分别使用 pad_left/pad_top 而不是对称假设。否则映射会有 0.5 像素级别的偏移。
4. 分辨率假设：
   - 代码假设 RESOLUTION 为方形或至少固定尺寸（宽、高均给定）。如果要更改 RESOLUTION 为非方形或不同纵横比，需检查所有依赖于 target_w/target_h 的缩放计算以及以中心/底部为参考的零点计算。
5. YOLO 与本地 padding 的差别：
   - YOLO 使用的 `letterbox` 与 `pad_image_to_square` 是两个独立的填充策略，分别用于检测与单表子图预处理。不要混淆两者的偏移量与缩放系数。
6. 数学与数值精度：
   - 椭圆拟合与交点求解可能面对退化矩阵（线性代数错误），需捕捉异常并提供安全退化（如拟合为默认圆或使用中心/半径 heuristic）。
7. 单位识别：
   - 单位（如 "MPa", "bar"）从 OCR 文本中解析并单独保存在 `unit_readings` / `unit_text`。这可用于后处理映射单位并在可视化中突出显示。

## 输入/输出“合同”（Contract，简短）

- 输入：原始 RGB 图像文件路径或图像数组（H_orig x W_orig x 3）；检测模型路径/句柄；关键点/分割/OCR 模型路径/句柄；参数 {RESOLUTION, thresholds...}
- 输出：每个检测到的仪表返回对象：{
    id: int,
    box: [x1,y1,x2,y2] (原图坐标),
    value: float | null,
    unit: string,
    metrics: {...} (可选),
  }
- 错误模式：若某步骤失败，返回错误字典并在输出 JSON 中记录（errors.json / all_errors.json）。

## 推荐的调试步骤与验证方法

1. 对单张图片启用 `--debug` 与 `--eval`：检查 `gauge_*` 目录下保存的中间图（crop_raw.jpg、crop_ocr_enhanced.jpg、heatmaps、plot_*）和 `result_full.json`（包含各阶段坐标与数据）。
2. 用可视化对照公式验证坐标变换：
   - 在 RESOLUTION 上绘制一个点 (x_m, y_m)，用逆变换映射回原图并在原图上绘制，确认两图上的点语义一致。
3. 用合成图（可控的表盘、已知刻度）测试从 OCR 到拟合到读数的端到端误差，检验 RANSAC 是否剔除明显的 OCR 错误。

## 可扩展点与改进建议（非必须）

- 在最终原图可视化中，把每个在 RESOLUTION 坐标系下的标注（针交点、OCR 边框）逆变换回原图并绘制，以便完整的可视化诊断。
- 将所有坐标映射函数封装成一个 utils 模块，统一管理 forward/backward transforms（并写单元测试覆盖不同长宽比与 pad 奇偶场景）。
- 提供选项让 OCR 直接在 padded_img 上运行（避免在 raw 和 enhanced 之间频繁做缩放），但需要验证识别率。

---

本文档旨在提供对 `pipeline.py` 处理细节的全面理解，尤其在图像尺寸流转与坐标变换方面。如果你想要，我可以：

- 根据此文档添加单元测试模板来验证坐标映射（示例点对点）；
- 生成一张可视化流程图；
- 或者把关键映射函数（forward/backward）抽象并添加在代码中（含小型测试）。

欢迎告诉我接下来你希望我做哪一步。