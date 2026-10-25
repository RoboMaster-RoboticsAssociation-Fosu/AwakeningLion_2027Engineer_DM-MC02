"""启动原版 COMTool 并加载本工程外部插件；配置及日志与固件源码分开保存。"""

import argparse
import copy
import json
import os
from pathlib import Path
import sys


def main() -> int:
    """首次生成单页配置，以后沿用用户修改；始终由 COMTool 自己管理串口。"""
    arguments = argparse.ArgumentParser(description=__doc__)
    arguments.add_argument("--data-dir", type=Path, required=True)
    options = arguments.parse_args()
    data_dir = options.data_dir.resolve()
    data_dir.mkdir(parents=True, exist_ok=True)
    os.chdir(data_dir)
    # pythonw 没有控制台流；原版 COMTool 的日志/print 需要可用的输出目标。
    log_stream = (data_dir / "startup.log").open("a", encoding="utf-8", buffering=1)
    sys.stdout = log_stream
    sys.stderr = log_stream
    from COMTool import parameters

    config_path = data_dir / "config.json"
    if not config_path.exists():
        config = copy.deepcopy(parameters.Parameters.config)
        config.update({"locale": "zh_CN", "skin": "dark", "currItem": "从臂控制角度"})
        config["pluginsInfo"]["external"] = {
            "slavearm_debug_link": {"path": str(Path(__file__).with_name("slavearm_debug_link.py"))}
        }
        config["items"] = [{
            "name": "从臂控制角度", "pluginId": "slavearm_debug_link",
            "config": {
                "conns": {"currConn": "serial", "serial": {"port": None, "baudrate": 115200}},
                "plugin": {"version": 1},
            },
        }]
        config_path.write_text(json.dumps(config, ensure_ascii=False, indent=2), encoding="utf-8")
    from COMTool.Main import main as comtool_main

    result = comtool_main()
    if result is None:
        # 语言/主题变更时沿用原版要求的重启，保留当前配置目录参数。
        os.execl(sys.executable, sys.executable, *sys.argv)
    return int(result)


if __name__ == "__main__":
    raise SystemExit(main())
