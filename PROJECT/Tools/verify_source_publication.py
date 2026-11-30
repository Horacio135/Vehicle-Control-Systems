"""Enforce source-only teaching references and verify historical reconstruction."""
from pathlib import Path
import hashlib,json,subprocess,zipfile
from reconstruct_historical import restore

ROOT=Path(__file__).resolve().parents[2]
files=[p for p in subprocess.check_output(['git','ls-files','-z'],cwd=ROOT).decode().split('\0') if p]
errors=[]
for relative in files:
    path=ROOT/relative
    if not path.is_file():
        errors.append('Tracked file missing: '+relative);continue
    if path.suffix.lower()=='.mlx':errors.append('Native teaching document: '+relative)
    if path.name.endswith('_local.m'):errors.append('Generated full historical source: '+relative)
    if path.suffix.lower() in {'.zip','.mlx','.bin'} and zipfile.is_zipfile(path):
        with zipfile.ZipFile(path) as archive:
            if any(n.lower().endswith('.mlx') or n=='matlab/document.xml' for n in archive.namelist()):
                errors.append('Archive contains a native teaching document: '+relative)
for folder in ['Base_Model','Bicicle_Dynamic_Model','ACC controller design','Trajectory Tracking']:
    if (ROOT/folder).exists():errors.append('Unconsolidated directory: '+folder)
index=json.loads((ROOT/'PROJECT/Documentation/historical_source_index.json').read_text())
for item in index['snapshots']:
    try:restore(ROOT/item['recipe'])
    except (OSError,ValueError) as error:errors.append(str(error))
    # Full inherited source must not be reintroduced in the public launcher.
    path=ROOT/item['source']
    if len(path.read_bytes())>1500:errors.append('Expected a small historical launcher: '+item['source'])
report={'success':not errors,'native_live_scripts_allowed':False,'historical_sources_verified':len(index['snapshots']),
        'shared_P2_lines_referenced':sum(x['shared_P2_lines'] for x in index['snapshots']),
        'errors':errors,'scope':'Publication structure and byte-identical source reconstruction, not a legal clearance or physical validation.'}
print(json.dumps(report,indent=2))
if errors:raise SystemExit(1)
