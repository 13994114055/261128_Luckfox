# 提取包回归帧

来源为`drone_vision_extract/onboard/fixtures`，八个文件按原字节复制，SHA256记录在[`red_lamp_vision_source.json`](../../../docs/red_lamp_vision_source.json)。

七个NV12文件均为320×240、115200字节；RAW10文件为320×240、stride=512。当前红色检测器对这些历史NV12帧的基线输出均为无检测，回归只比对迁移行为。真实RAW10历史帧也应正常转换并输出无红色目标；红灯正例使用独立合成数据覆盖。

这些文件不是当前机体实拍验收数据，不用于证明当前相机、场景或飞行识别效果。运行中采集的数据继续放在被忽略的captures等目录。
