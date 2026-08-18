import os
import re

TARGET_DIR = "/home/user/bunker_ws/src/bunker_core"

def process_file(filepath):
    try:
        with open(filepath, 'r', encoding='utf-8') as f:
            content = f.read()
    except Exception:
        return

    orig_content = content
    
    # Replace absolute workspace paths
    content = content.replace("abd_ws_2/src/tests/tests", "bunker_ws/src/bunker_core/bunker_core")
    content = content.replace("abd_ws_2/src/tests", "bunker_ws/src/bunker_core")
    
    # Generic workspace replacements just in case
    content = content.replace("abd_ws/src/tests/tests", "bunker_ws/src/bunker_core/bunker_core")
    content = content.replace("abd_ws/src/tests", "bunker_ws/src/bunker_core")

    # Replace specific package declarations
    content = content.replace("package='tests'", "package='bunker_core'")
    content = content.replace("package_name = 'tests'", "package_name = 'bunker_core'")
    content = content.replace("<name>tests</name>", "<name>bunker_core</name>")
    
    # Replace entry points and imports
    # Match "tests.whatever" -> "bunker_core.whatever"
    content = re.sub(r'\btests\.', 'bunker_core.', content)
    
    # Replace command line like "ros2 launch tests"
    content = re.sub(r'\btests\b(\s+\S+\.launch\.py)', r'bunker_core\1', content)
    
    # Replace setup.cfg script paths
    content = content.replace("lib/tests", "lib/bunker_core")
    
    if orig_content != content:
        with open(filepath, 'w', encoding='utf-8') as f:
            f.write(content)
        print(f"Updated {filepath}")

for root, dirs, files in os.walk(TARGET_DIR):
    for name in files:
        if name.endswith((".py", ".xml", ".cfg", ".yaml", ".ipynb")):
            filepath = os.path.join(root, name)
            process_file(filepath)

print("Done replacing.")
