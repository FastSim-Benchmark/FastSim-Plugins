# Verification record

- Date: 2026-08-20
- Python: 3.11.14
- Scope: repository root

Every implementation phase was followed by its focused test before work moved
to the next phase. The host command sets `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1` for
the reason recorded in ADR D006.

| Phase | Focused verification | Result |
| --- | --- | --- |
| A | `python -m pytest -q tests/test_package.py` | 2 passed |
| B | `python -m pytest -q tests/config/test_document.py` | 12 passed |
| C | `python -m pytest -q tests/motions/test_models_and_codec.py` | 35 passed |
| D | `python -m pytest -q tests/actions/test_definitions.py` | 54 passed |
| E | `python -m pytest -q tests/ports/test_contracts.py` | 9 passed |
| F | `python -m pytest -q tests/runtime/test_engine_and_host.py` | 8 passed |
| G | `python -m pytest -q tests/runtime/test_engine_and_host.py tests/recovery/test_retry_snapshot.py` | 16 passed |
| H | `python -m pytest -q tests/config/test_admission.py` | 12 passed |
| I | `python -m pytest -q tests/examples/test_pick_example.py` | 2 passed |
| Compatibility | `python -m pytest -q tests/compat/test_expansion.py` | 5 passed |
| Integration contract | `python -m pytest -q tests/docs/test_integration_guide.py` | 4 passed |

The final release checks are:

```bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python -m pytest -q
python -m mypy
python -m compileall -q scenario fastsim_plugin_mission.task
PYTHONPATH=. python -c '<import scenario, fastsim_plugin_mission.task, and fastsim_plugin_mission.task.unisolver>'
python -m build --sdist --wheel
```

The build check inspects both archives for the unified package metadata,
the `scenario` and `fastsim_plugin_mission.task` packages, the nested
`fastsim_plugin_mission.task.unisolver` implementation, Plugin manifest/schema/preset artifacts,
and typed package markers.

## Final result

- Full unified pytest suite: 260 passed.
- Strict mypy: no issues in 81 Plugin, Task, and nested UniSolver production
  source files.
- Byte compilation: all Plugin, Task, and nested UniSolver packages compiled
  successfully.
- Packaging: the unified wheel and source distribution built successfully.

# 验证记录

- 日期：2026-08-20
- Python：3.11.14
- 范围：仓库根目录

每个实现阶段结束后，都先运行对应的聚焦测试再进入下一阶段。宿主命令设置
`PYTEST_DISABLE_PLUGIN_AUTOLOAD=1`，原因记录在 ADR D006 中。

| 阶段 | 聚焦验证 | 结果 |
| --- | --- | --- |
| A | `python -m pytest -q tests/test_package.py` | 2 passed |
| B | `python -m pytest -q tests/config/test_document.py` | 12 passed |
| C | `python -m pytest -q tests/motions/test_models_and_codec.py` | 35 passed |
| D | `python -m pytest -q tests/actions/test_definitions.py` | 54 passed |
| E | `python -m pytest -q tests/ports/test_contracts.py` | 9 passed |
| F | `python -m pytest -q tests/runtime/test_engine_and_host.py` | 8 passed |
| G | `python -m pytest -q tests/runtime/test_engine_and_host.py tests/recovery/test_retry_snapshot.py` | 16 passed |
| H | `python -m pytest -q tests/config/test_admission.py` | 12 passed |
| I | `python -m pytest -q tests/examples/test_pick_example.py` | 2 passed |
| 兼容层 | `python -m pytest -q tests/compat/test_expansion.py` | 5 passed |
| 集成契约 | `python -m pytest -q tests/docs/test_integration_guide.py` | 4 passed |

最终发布检查如下：

```bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python -m pytest -q
python -m mypy
python -m compileall -q scenario fastsim_plugin_mission.task
PYTHONPATH=. python -c '<import scenario, fastsim_plugin_mission.task, and fastsim_plugin_mission.task.unisolver>'
python -m build --sdist --wheel
```

构建检查会检查两个归档中的统一 package metadata、`scenario` 与 `fastsim_plugin_mission.task`
package、内嵌 `fastsim_plugin_mission.task.unisolver` 实现、Plugin manifest/schema/preset artifact，以及
typed package marker。

## 最终结果

- 完整统一 pytest suite：260 passed。
- 严格 mypy：81 个 Plugin、Task 与内嵌 UniSolver 生产源码无问题。
- 字节码编译：所有 Plugin、Task 与内嵌 UniSolver package 均编译成功。
- 打包：统一 wheel 与 source distribution 均构建成功。
