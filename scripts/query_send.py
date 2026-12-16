"""把中文指令解析成 YOLO-World 英文词表，发到 /target_query。

用法（WSL 或 Jetson，需 source ROS）：
    python3 query_send.py "找红色的杯子"          # 注入词表 + 触发搜索
    python3 query_send.py --inject "找纸盒"       # 只注入词表，不触发搜索
    python3 query_send.py --list                  # 看支持哪些词

解析结果示例：
    "找红色的杯子" -> red cup,cup
    "找纸盒"       -> cardboard box,box

为什么加多个词（颜色词 + 物体词）：
    YOLO-World 是开放词汇检测，argmax 在词表里选一个。
    只给 "cup" 时，模型分不清颜色；给 "red cup" 和 "cup" 一起，
    颜色对了的那条置信度更高，颜色也变成软约束。
    （这是阶段 1 的词表消融实验结论：6/6 正确）

中文 -> 英文为什么要查表：
    CLIP 的文本编码器以英文训练为主，中文词嵌入质量差。
    颜色/物体各查一次，拼成 "red cup"。
"""

import sys
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Empty, String

COLORS = {
    '红': 'red', '蓝': 'blue', '黑': 'black', '白': 'white',
    '绿': 'green', '黄': 'yellow', '橙': 'orange', '紫': 'purple',
    '灰': 'gray', '棕': 'brown', '粉': 'pink', '青': 'cyan',
}

OBJECTS = {
    '马克杯': 'mug', '水杯': 'cup', '杯子': 'cup', '杯': 'cup',
    '纸箱': 'cardboard box', '纸盒': 'cardboard box', '盒子': 'box', '箱': 'box',
    '瓶子': 'bottle', '瓶': 'bottle',
    '书': 'book', '球': 'ball', '鞋子': 'shoe', '鞋': 'shoe',
    '椅子': 'chair', '桌子': 'table', '手机': 'cell phone',
    '电脑': 'laptop', '鼠标': 'computer mouse', '键盘': 'keyboard',
    '背包': 'backpack', '伞': 'umbrella', '垃圾桶': 'trash can',
    '玩具': 'toy',
}

# 复合词给一个更通用的兜底词。
# 实测：只给 'cardboard box' 一个词置信度 0.26~0.32，
# 给 'cardboard box,box,carton' 时是 0.36~0.42。
# YOLO-World 是开放词汇，多给近义词让 argmax 有得选，置信度更高。
ALIASES = {
    'cardboard box': ['box'],
    'mug': ['cup'],
    'cell phone': ['phone'],
    'computer mouse': ['mouse'],
}


def parse(text):
    """中文指令 -> 英文词表字符串（逗号分隔）。"""
    color = None
    for cn, en in COLORS.items():
        if cn in text:
            color = en
            break

    obj = None
    # 先匹配长词（'马克杯' 优先于 '杯'）
    for cn in sorted(OBJECTS, key=len, reverse=True):
        if cn in text:
            obj = OBJECTS[cn]
            break

    if obj is None:
        return None

    words = []
    if color:
        words.append('%s %s' % (color, obj))
    words.append(obj)
    for alias in ALIASES.get(obj, []):
        words.append(alias)
    return ','.join(words)


def list_words():
    print('=== 支持的颜色 ===')
    print('  ' + ' '.join(COLORS))
    print('=== 支持的物体 ===')
    print('  ' + ' '.join(OBJECTS))
    print()
    print('用法：python3 query_send.py "找红色的杯子"')


def send(words, trigger=True):
    """发送目标词表；trigger=True 时再显式发 /search/trigger。

    ⚠️ 2026-12-15 起 /target_query 只注入词表、不再触发搜索
       （否则清空词表的空消息也会触发任务）。任务触发只走 /search/trigger。
    """
    rclpy.init()
    node = rclpy.create_node('query_send')
    pub = node.create_publisher(String, '/target_query', 10)
    trig_pub = node.create_publisher(Empty, '/search/trigger', 10)
    msg = String()
    msg.data = words
    # 等 DDS 发现订阅者
    for _ in range(40):
        rclpy.spin_once(node, timeout_sec=0.05)
    for _ in range(3):
        pub.publish(msg)
        time.sleep(0.05)
    if trigger:
        # 让词表先到 search_manager，再发显式触发
        for _ in range(10):
            rclpy.spin_once(node, timeout_sec=0.02)
        trig = Empty()
        for _ in range(3):
            trig_pub.publish(trig)
            time.sleep(0.05)
        node.get_logger().info('已发送词表: %s + /search/trigger' % words)
    else:
        node.get_logger().info('已发送词表: %s（不触发）' % words)
    node.destroy_node()
    rclpy.shutdown()


def main():
    raw = sys.argv[1:]
    inject_only = '--inject' in raw
    args = [a for a in raw if not a.startswith('--')]
    if not args or args[0] in ('-h', '--help'):
        print(__doc__)
        return 0
    if args[0] == '--list':
        list_words()
        return 0

    text = ' '.join(args)
    words = parse(text)
    if words is None:
        print('解析失败：「%s」里没找到认识的物体。' % text)
        print('（用 --list 看支持哪些词）')
        return 1
    print('「%s」 -> %s' % (text, words))
    send(words, trigger=not inject_only)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
