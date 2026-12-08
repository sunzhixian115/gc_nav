# 串口节点 -> 点位执行：电控最近一帧状态
uint8 NOT_STARTED = 0
uint8 IDLE = 1        # 非作业中
uint8 WORKING = 2
uint8 FAILED = 3

bool link_ok          # 最近 mcu_timeout 内收到过有效帧
uint8 state
uint8 point_idx       # 刚执行完第几个点，初始 0
