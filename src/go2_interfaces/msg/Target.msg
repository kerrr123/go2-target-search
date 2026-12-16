# 感知层的唯一输出：一个目标，以及下游控制真正需要的量。
#
# 设计原则：下游（伺服/状态机/运动桥）只依赖这个接口，
# 不知道也不关心检测是 YOLO-World、GroundingDINO 还是 TensorRT。
# 换后端 = 换检测节点内部实现，本消息不变。

std_msgs/Header header

# ---- 是否找到可信目标 ----
# false 时后面的几何字段全部无效（全 0），下游只看 valid 决定要不要动
bool     valid

# ---- 检测结果 ----
string   label            # 词表里的那个词，如 "black cup"
float32  score            # 置信度
uint32   x1               # 框左上角（像素）
uint32   y1
uint32   x2               # 框右下角（像素）
uint32   y2

# ---- 对控制直接有用的派生量 ----
float32  distance_m       # 目标距离（米）；0.0 = 未知，尚未实现测距
float32  dx_px            # 框中心 - 画面中心；正 = 目标偏右（该右转）
float32  dy_px            # 正 = 目标偏下
uint32   img_width        # 产生该框时的图像尺寸，用于把像素换算成角度
uint32   img_height

# ---- 状态机（后期由 servo 节点填写，检测节点只填 STATE_TRACK 之前的）----
uint8 STATE_NONE     = 0
uint8 STATE_SEARCH   = 1
uint8 STATE_TRACK    = 2
uint8 STATE_APPROACH = 3
uint8 STATE_ARRIVE   = 4
uint8 STATE_LOST     = 5

uint8    state
