# 建塔处状态；index = 场地编号 0..7
# 0/1：本方 L1 私有位（红蓝各自的 0/1）
# 2/3：L1 公共位（塔顶 x12 侧 / 五色石侧）
# 4..7：L2 公共位（右下起顺时针）
std_msgs/Header header

uint8 TEAM_RED=0
uint8 TEAM_BLUE=1
uint8 team

# 状态枚举（只用于 state 字段）
uint8 STATE_EMPTY=0
uint8 STATE_BASE=1
uint8 STATE_FULL=2
uint8 STATE_UNKNOWN=9

# 帧序号，订阅端用于丢帧检测
uint32 seq

# index 0..7 -> state
uint8[8] state
