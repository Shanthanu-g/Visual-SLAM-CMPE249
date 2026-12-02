"""Add a read-only map identity accessor without changing the class layout."""
from pathlib import Path
import subprocess

root = Path('/opt/cmpe249/third_party/ORB_SLAM3')
header = root / 'include/System.h'
text = header.read_text()
if 'GetCurrentMapId()' not in text:
    anchor = '    int GetTrackingState();'
    if text.count(anchor) != 1:
        raise RuntimeError('Inspect the upstream tracking diagnostics before patching')
    text = text.replace(anchor, anchor + '\n    // Read-only identity for detecting map resets in live control.\n    unsigned long GetCurrentMapId() { return mpAtlas->GetCurrentMap()->GetId(); }')
    header.write_text(text)
project = Path(__file__).resolve().parents[2]
patch = subprocess.run(['git', '-C', str(root), 'diff'], capture_output=True, text=True, check=True)
(project / 'results/setup/orb-compatibility.patch').write_text(patch.stdout)
