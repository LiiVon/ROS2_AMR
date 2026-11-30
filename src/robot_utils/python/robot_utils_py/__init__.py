"""`robot_utils` 的 Python 侧常量入口。

只暴露自动生成的 `names` 模块：launch 与 Python 工具通过
`from robot_utils_py.names import topics, services` 使用话题名/服务名，
避免与 C++ 侧 `topic_names.hpp` / `service_names.hpp` 产生第二份真值。
"""

from .names import services, topics

__all__ = ["services", "topics"]
