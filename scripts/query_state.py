"""目标词表状态持久化（search_manager 与 go2_detector 共享）。

为什么要有这个文件
------------------
/target_query 同时被 search_manager 和 go2_detector 订阅，两边的词表以前只在
各自内存里：任一方重启，另一方还在用旧词表（或空词表），就会拒绝触发 / 空跑；
手动清空词表的空消息也随重启“复活”。这里把词表落盘到同一个文件，收到消息就
原子写入，节点启动时读回，双方自动对齐。写入对发布者透明，不依赖 QoS。

语义与 /target_query 保持一致：
    非空 = 注入词表；空串 / 空文件 = 清除词表。
文件只保存词表本身，不保存“是否触发”；任何加载都不会触发任务
（触发仍只认 /search/trigger）。

文件格式：UTF-8 一行文本，逗号分隔（沿用 /target_query 原文，去掉首尾空白）。
写入方式：同目录临时文件 + fsync + os.replace（原子），失败只记日志不抛出。
"""

import os
import tempfile

# 默认路径；两个节点的 query_file 参数默认值都取这里
DEFAULT_QUERY_FILE = '~/go2/target_query.txt'
# 允许的 query_file 基目录：部署目录（~/go2）与临时目录（/tmp 等）。
# 防任意文件读写（C-04）：realpath 之后必须落在这些基目录内。
ALLOWED_QUERY_BASES = ('~/go2',)


def allowed_query_bases():
    """返回允许的基目录（realpath 后、去重）。"""
    bases = []
    for candidate in list(ALLOWED_QUERY_BASES) + [tempfile.gettempdir(), '/tmp']:
        real = os.path.realpath(os.path.expanduser(candidate))
        if real not in bases:
            bases.append(real)
    return bases


def is_safe_query_path(path):
    """query_file 路径是否安全：非目录、realpath 位于允许基目录内。"""
    if path is None:
        return False
    raw = str(path).strip()
    if not raw:
        return False
    expanded = os.path.expanduser(raw)
    if expanded.endswith(os.sep) or (os.altsep and expanded.endswith(os.altsep)):
        return False
    real = os.path.realpath(expanded)
    try:
        if os.path.isdir(real):
            return False
    except OSError:
        return False
    for base in allowed_query_bases():
        try:
            if os.path.commonpath([real, base]) == base:
                return True
        except ValueError:
            continue
    return False


def resolve_query_file(path=None, log=None):
    """校验并解析 query_file：不在允许目录（或是目录）→ 记 warn 并回退默认。

    返回 realpath 后的路径。回退默认路径为 ~/go2/target_query.txt，避免任意
    路径被读取/原子写入。`path` 为空时按默认路径处理。
    """
    raw = str(path).strip() if path is not None else ''
    if not raw:
        raw = DEFAULT_QUERY_FILE
    if is_safe_query_path(raw):
        return os.path.realpath(os.path.expanduser(raw))
    default = os.path.realpath(os.path.expanduser(DEFAULT_QUERY_FILE))
    _log(log, 'query_file=%r 不在允许目录内或是目录（允许：%s）→ 回退默认 %s'
         % (raw, '、'.join(allowed_query_bases()), default))
    return default


def query_file_path(path=None):
    """展开 ~ 并转成字符串；path 为空时用默认路径。"""
    return os.path.expanduser(str(path or DEFAULT_QUERY_FILE))


def normalize(text):
    """去掉首尾空白（空串表示清除）；None 视为空串。"""
    if text is None:
        return ''
    return str(text).strip()


def parse_classes(text):
    """词表文本 -> 词表列表；兼容中文逗号，空串返回 []。"""
    text = normalize(text).replace('，', ',')
    return [c.strip() for c in text.split(',') if c.strip()]


def load(path=None, log=None):
    """读取词表文件；不存在返回 ''，读取/解码失败记日志后按空词表处理。

    不抛出异常：文件损坏、权限不足不应在节点启动时把节点带崩。
    """
    p = resolve_query_file(path, log=log)
    try:
        with open(p, 'r', encoding='utf-8') as f:
            return normalize(f.read())
    except FileNotFoundError:
        return ''
    except Exception as exc:                     # noqa: BLE001
        _log(log, '读取词表文件失败（按空词表处理）: %s: %s' % (p, exc))
        return ''


def save(path=None, text='', log=None):
    """原子写入词表；空串也写空文件。成功返回 True，失败只记日志并返回 False。"""
    p = resolve_query_file(path, log=log)
    data = normalize(text)
    tmp = None
    try:
        d = os.path.dirname(p) or '.'
        os.makedirs(d, exist_ok=True)
        fd, tmp = tempfile.mkstemp(
            prefix='.target_query.', suffix='.tmp', dir=d)
        with os.fdopen(fd, 'w', encoding='utf-8', newline='\n') as f:
            f.write(data)
            f.flush()
            os.fsync(f.fileno())
        os.replace(tmp, p)
        tmp = None
        return True
    except Exception as exc:                     # noqa: BLE001
        _log(log, '写入词表文件失败: %s: %s' % (p, exc))
        return False
    finally:
        if tmp is not None:
            try:
                os.unlink(tmp)
            except OSError:
                pass


def _log(log, message):
    if log is None:
        return
    try:
        log(message)
    except Exception:                            # noqa: BLE001
        pass
