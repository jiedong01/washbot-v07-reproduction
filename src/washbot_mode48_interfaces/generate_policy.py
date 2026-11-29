"""Generate C++ constants from the one checked-in policy parameter source."""
import json, pathlib, sys
data=json.loads(pathlib.Path(sys.argv[1]).read_text())
out=pathlib.Path(sys.argv[2]);out.parent.mkdir(parents=True,exist_ok=True)
out.write_text('#pragma once\nnamespace mode48 { namespace side_config {\n'+''.join(
    f'inline constexpr double {k} = {v!r};\n' for k,v in data.items())+'}}\n')
