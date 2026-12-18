"""Check dashboard syntax and static RPC names without importing board libraries."""
import ast
from pathlib import Path
import re

root = Path(__file__).resolve().parents[1]
source = (root / "dashboard/main.py").read_text(encoding="utf-8-sig")
tree = ast.parse(source)
compile(tree, "dashboard/main.py", "exec")
sketch = (root / "firmware/QuadX/QuadX.ino").read_text(encoding="utf-8-sig")
provided = set(re.findall(r'Bridge\.provide(?:_safe)?\(\s*"([^"]+)"', sketch))
used = set()
for call in ast.walk(tree):
    if not isinstance(call, ast.Call):
        continue
    name = ast.unparse(call.func)
    if name not in ("Bridge.call", "pid_tuner_command"):
        continue
    method = call.args[0]
    if name == "Bridge.call" and isinstance(method, ast.Name) and method.id == "command":
        continue  # The wrapper's literal call sites are checked separately.
    used.add(ast.literal_eval(method))
    if isinstance(method, ast.Constant) and method.value == "set_control":
        keys = [ast.literal_eval(arg.args[0].slice) for arg in call.args[1:]]
        if keys != ["roll", "pitch", "throttle", "yaw"]:
            raise SystemExit(f"Unexpected control order: {keys}")
if not used or used - provided:
    raise SystemExit(f"Check dashboard calls. Missing firmware methods: {used - provided}")
print(f"Matched {len(used)} dashboard methods to {len(provided)} firmware registrations.")
