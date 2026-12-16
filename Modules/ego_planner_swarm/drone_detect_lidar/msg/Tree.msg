# 单棵树干检测结果
uint32 id              # 树的唯一 ID
float64 x              # 树干底部中心 X (world/LIO frame)
float64 y              # 树干底部中心 Y (world/LIO frame)
float64 z_base         # 树干底部 Z (m)
float64 height         # 树干观测段长度 (m)
float64 diameter       # 树干直径 (m)
float64 linearity      # PCA 线性度 [0,1]，越高越像树干
float64 planarity      # PCA 平面度 [0,1]，排除扁平物体
float64 roundness      # 横截面圆度 [0,1]，越高越接近圆形
float64 confidence     # 检测置信度 [0,1]
float64 axis_x         # 树干单位轴向 X（向上，全 0 表示默认竖直 (0,0,1)）
float64 axis_y         # 树干单位轴向 Y
float64 axis_z         # 树干单位轴向 Z
