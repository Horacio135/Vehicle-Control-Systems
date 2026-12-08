"""Enforce source-only teaching references and verify historical reconstruction."""
from pathlib import Path
import hashlib,json,re,subprocess,zipfile
import xml.etree.ElementTree as ET
from reconstruct_historical import restore

ROOT=Path(__file__).resolve().parents[2]
files=[p for p in subprocess.check_output(['git','ls-files','-z'],cwd=ROOT).decode().split('\0') if p]
errors=[]
APPROVED_LIVE={'PROJECT/Current State/FS_Horacio.mlx':'dfaebfd8624aff70875d250434bce75b3af945ce5789facae634baf2eba0fb91'}
policy=json.loads((ROOT/'PROJECT/Tools/teaching_prose_fingerprints.json').read_text())
fingerprints=set(policy['fingerprints']);n=policy['words_per_fingerprint'];scanned=0
def inspect_prose(text,name):
    global scanned
    # Stripping comment markers also detects prose disguised as MATLAB comments.
    normalized=re.sub(r'^\s*%+\s*','',text,flags=re.M)
    words=re.sub(r'[^\w]+',' ',normalized,flags=re.UNICODE).strip().casefold().split()
    for i in range(len(words)-n+1):
        phrase=' '.join(words[i:i+n])
        if hashlib.sha256(phrase.encode('utf-8')).hexdigest() in fingerprints:
            errors.append('Teaching prose copied outside code cells: '+name)
            break
    scanned+=1
for relative in files:
    path=ROOT/relative
    if not path.is_file():
        errors.append('Tracked file missing: '+relative);continue
    approved=relative in APPROVED_LIVE and hashlib.sha256(path.read_bytes()).hexdigest()==APPROVED_LIVE[relative]
    if path.suffix.lower()=='.mlx' and not approved:errors.append('Unapproved native Live Script: '+relative)
    if approved:
        with zipfile.ZipFile(path) as live:
            text=' '.join(ET.fromstring(live.read('matlab/document.xml')).itertext())
            inspect_prose(text,relative+' [native extracted text]')
    if path.name.endswith('_local.m'):errors.append('Generated full historical source: '+relative)
    if path.suffix.lower()=='.m':inspect_prose(path.read_text(encoding='utf-8-sig'),relative)
    if path.suffix.lower() in {'.zip','.mlx','.bin'} and zipfile.is_zipfile(path):
        with zipfile.ZipFile(path) as archive:
            if not approved and any(n.lower().endswith('.mlx') or n=='matlab/document.xml' for n in archive.namelist()):
                errors.append('Archive contains a native teaching document: '+relative)
for folder in ['Base_Model','Bicicle_Dynamic_Model','ACC controller design','Trajectory Tracking']:
    if (ROOT/folder).exists():errors.append('Unconsolidated directory: '+folder)
base_code=ROOT/'PROJECT/base code'
if not base_code.is_dir():errors.append('Missing completed base-code directory')
if not (base_code/'README.md').is_file():errors.append('Missing project-authored base-code navigation README')
if not (ROOT/'PROJECT/Development/minor improvements/README.md').is_file():errors.append('Missing auxiliary-improvements documentation')
index=json.loads((ROOT/'PROJECT/Tools/Provenance/historical_source_index.json').read_text())
for item in index['snapshots']:
    try:inspect_prose(restore(ROOT/item['recipe']).decode('utf-8'),item['source']+' [reconstructed]')
    except (OSError,ValueError) as error:errors.append(str(error))
    # Full inherited source must not be reintroduced in the public launcher.
    path=ROOT/item['source']
    if len(path.read_bytes())>1500:errors.append('Expected a small historical launcher: '+item['source'])
report={'success':not errors,'approved_project_live_scripts':list(APPROVED_LIVE),'historical_sources_verified':len(index['snapshots']),
        'MATLAB_sources_checked_for_teaching_prose':scanned,
        'shared_P2_lines_referenced':sum(x['shared_P2_lines'] for x in index['snapshots']),
        'errors':errors,'scope':'Publication structure and byte-identical source reconstruction, not a legal clearance or physical validation.'}
print(json.dumps(report,indent=2))
if errors:raise SystemExit(1)
