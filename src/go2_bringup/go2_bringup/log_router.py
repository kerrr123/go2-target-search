"""把 launch 内多个服务的屏幕输出按进程名分流到各自的日志文件。

为什么需要它
------------
原来 ``start_search.sh`` 用 ``bash run_mux.sh > /tmp/mux.log`` 这类 shell 重定向，
一个服务一个日志文件。改用 ``wsl_stack.launch.py`` 后，detector、Nav2 通过
``IncludeLaunchDescription`` 被包含进来，它们节点里写死的 ``output='screen'``
会把 stdout/stderr 交给父 launch 唯一的 screen handler（最终写到父进程 stdout），
launch 本身没有「按 include 分别重定向到文件」的能力。而前端的 ``/api/logs``
固定读 ``/tmp/search.log``、``/tmp/mux.log``、``/tmp/det.log``、``/tmp/nav2.log``、
``/tmp/web.log``，所以这里在 launch 启动前把 ``launch.logging`` 的全局 screen
handler 换成按进程名路由的写文件 handler：

* logger 名形如 ``<进程名>-<序号>-stdout`` / ``-stderr``（launch 内部命名），
  strip 掉 ``-stdout/-stderr`` 和 ``-<序号>`` 后得到进程名（可执行文件名；
  Node 未传 exec_name 时就是 executable 的 basename）；
* 命中 ``routes`` 的写到对应文件，其余写到 ``default_log``
  （WSL 侧默认是 nav2.log，Nav2 节点日志全部落那里）；
* 只影响本 launch 新建的 logger；``launch`` 顶层 logger 在替换前已创建，
  仍写父进程 stdout（start_search 把它重定向到 /tmp/bringup.log）；
* 每个路由文件在 launch 启动时清空，等价于原来 shell 的 ``>`` 重定向。

注意：这是基于 Humble launch 1.0.x 实现的（Jetson 侧 jetson_stack 不依赖它，
由 start_search 的 shell 重定向分日志）。若未来 ROS 版本改动 launch 内部
logger 命名，最坏情况是日志全部落到 default_log，不影响节点运行。
"""
import logging
import os
import re

import launch.logging

_LOGGER_NAME_SUFFIXES = ('-stdout', '-stderr')
_PROCESS_INDEX_SUFFIX = re.compile(r'-\d+$')

# 保持引用，防止 handler 被垃圾回收（launch_config.screen_handler 也持有它）
_ACTIVE_ROUTER = None


class _ProcessLogRouter(logging.Handler):
    """按进程名把日志记录追加到各自文件的 logging.Handler。"""

    def __init__(self, routes, default_log):
        super().__init__()
        self._routes = dict(routes)
        self._default_log = default_log
        self._files = {}
        self._formatters = {}
        self._default_formatter = logging.Formatter(
            '[{levelname}] [{name}]: {msg}', style='{')
        self.setFormatter(self._default_formatter)
        # 启动时清空本栈约定的日志文件（与旧 start_search 的 > 重定向一致）
        for path in set(self._routes.values()) | {self._default_log}:
            self._truncate(path)

    @staticmethod
    def _truncate(path):
        try:
            directory = os.path.dirname(path)
            if directory:
                os.makedirs(directory, exist_ok=True)
            with open(path, 'w', encoding='utf-8'):
                pass
        except OSError:
            pass

    def setFormatterFor(self, logger, formatter):
        """与 launch.logging.handlers 的 with_per_logger_formatting 接口保持一致。"""
        name = logger if isinstance(logger, str) else logger.name
        self._formatters[name] = formatter
        return self

    @staticmethod
    def _base_name(logger_name):
        name = logger_name
        for suffix in _LOGGER_NAME_SUFFIXES:
            if name.endswith(suffix):
                name = name[:-len(suffix)]
                break
        return _PROCESS_INDEX_SUFFIX.sub('', name)

    def _target_path(self, logger_name):
        base = self._base_name(logger_name)
        if base in self._routes:
            return self._routes[base]
        return self._default_log

    def _file_for(self, path):
        handle = self._files.get(path)
        if handle is None:
            directory = os.path.dirname(path)
            if directory:
                os.makedirs(directory, exist_ok=True)
            handle = open(path, 'a', encoding='utf-8')
            self._files[path] = handle
        return handle

    def emit(self, record):
        try:
            path = self._target_path(record.name)
            formatter = self._formatters.get(record.name, self._default_formatter)
            line = formatter.format(record)
            handle = self._file_for(path)
            handle.write(line + '\n')
            handle.flush()
        except Exception:  # 日志路由失败不能拖垮 bringup
            self.handleError(record)

    def close(self):
        for handle in self._files.values():
            try:
                handle.close()
            except Exception:
                pass
        self._files.clear()
        super().close()


def install_log_router(routes, default_log):
    """替换 launch 的全局 screen handler，返回新建的 router（并保持引用）。

    :param routes: {进程名: 日志文件路径}，进程名是可执行文件名（如 detector_node）。
    :param default_log: 未命中 routes 的日志写到这个文件（如 /tmp/nav2.log）。
    """
    global _ACTIVE_ROUTER
    config = launch.logging.launch_config
    if getattr(config, 'screen_handler', None) is None:
        # 确保 launch 完成默认初始化
        config.get_screen_handler()
    router = _ProcessLogRouter(routes, default_log)
    config.screen_handler = router
    _ACTIVE_ROUTER = router
    return router
