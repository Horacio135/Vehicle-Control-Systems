"""Verify the reorganized project, recorded evidence and source-only publication."""
from pathlib import Path
from urllib.parse import unquote,urlsplit
import csv,hashlib,json,re,subprocess,sys
from reconstruct_historical import restore

ROOT=Path(__file__).resolve().parents[2]
expected={'base code','Development','Results','Current State','Tools'}
errors=[];checked=0
actual={p.name for p in (ROOT/'PROJECT').iterdir() if p.is_dir()}
if actual!=expected:errors.append('PROJECT area mismatch: '+str(actual^expected))
for folder in (ROOT/'PROJECT').rglob('*'):
 if folder.is_dir() and len(folder.relative_to(ROOT/'PROJECT').parts)>3 and 'Resultados' not in folder.parts:errors.append('Folder deeper than level 3: '+str(folder.relative_to(ROOT)))
for name in expected:
 if not (ROOT/'PROJECT'/name/'README.md').is_file():errors.append('Area README missing: '+name)
files=[x for x in subprocess.check_output(['git','ls-files','-z'],cwd=ROOT).decode().split('\0') if x]
for relative in files:
 p=ROOT/relative
 if not p.is_file():errors.append('Tracked file missing: '+relative);continue
 if p.stat().st_size>=100_000_000:errors.append('Artifact reaches GitHub 100 MB limit: '+relative)
 if p.suffix=='.md':
  text=p.read_text(encoding='utf-8-sig')
  for m in re.finditer(r'!?\[[^\]]*\]\((?:<([^>]+)>|([^\s)]+))(?:\s+"[^"]*")?\)',text):
   ref=m.group(1) or m.group(2)
   if ref.startswith(('http:','https:','mailto:','#')):continue
   target=(p.parent/unquote(urlsplit(ref).path)).resolve();checked+=1
   if not target.exists():errors.append('Broken link: '+relative+' -> '+ref)
index=json.loads((ROOT/'PROJECT/Tools/Provenance/historical_source_index.json').read_text(encoding='utf-8-sig'))
for item in index['snapshots']:
 try:restore(ROOT/item['recipe'])
 except (OSError,ValueError) as e:errors.append(str(e))
aliases=json.loads((ROOT/'PROJECT/Tools/Provenance/deduplication.json').read_text(encoding='utf-8-sig'))['exact_content_aliases']
rows=list(csv.DictReader((ROOT/'PROJECT/Results/Data/summary_all_runs.csv').open(encoding='utf-8-sig')))
for row in rows:
 relative='PROJECT/Results/Data/'+row['dataset']+'_'+row['case']+'.csv'
 if not (ROOT/aliases.get(relative,relative)).is_file():errors.append('Missing historical telemetry: '+relative)
catalog=json.loads((ROOT/'gallery/catalog.json').read_text(encoding='utf-8-sig'))
html=(ROOT/'gallery/index.html').read_text(encoding='utf-8')
start=html.index('const catalogue =')+len('const catalogue =')
embedded,_=json.JSONDecoder().raw_decode(html[start:].lstrip())
if embedded!=catalog:errors.append('Gallery catalogue mismatch')
for item in catalog:
 if not (ROOT/item['path']).is_file():errors.append('Gallery artifact missing: '+item['path'])
 if item['include'] and not (ROOT/item['poster']).is_file():errors.append('Poster missing: '+item['poster'])
selected=json.loads((ROOT/'PROJECT/Results/Complete Loop/Selected_14_2026_11_30/Summary.json').read_text(encoding='utf-8-sig'))
assert abs(selected['tiempo_s']-47.168)<1e-9
selectedV3=json.loads((ROOT/'PROJECT/Results/Complete Loop/Selection_V3_2026_12_08/Summary.json').read_text(encoding='utf-8-sig'))
assert selectedV3['finalizacion']=='Vuelta completada' and selectedV3['R'][0][0]==.85**2
expected_current={'controlLateral.m', 'estimador.m', 'modeloDinamico.m', 'controlador.m', 'controlLongitudinal.m', 'README.md', 'emergencia.m', 'sensores.m', 'FS_Horacio.mlx', 'controlABS.m', 'controlTC.m', 'controlESC.m'}
assert {p.name for p in (ROOT/'PROJECT/Current State').iterdir() if p.name!='Resultados'}==expected_current
assert all((ROOT/'PROJECT/Current State'/name).is_file() for name in expected_current)
final_delivery=subprocess.run([sys.executable,str(ROOT/'PROJECT/Tools/verify_final_delivery.py')],capture_output=True,text=True)
if final_delivery.returncode:errors.append('Final delivery check failed: '+final_delivery.stdout+final_delivery.stderr)
privacy=subprocess.run([sys.executable,str(ROOT/'PROJECT/Tools/verify_source_publication.py')],capture_output=True,text=True)
if privacy.returncode:errors.append('Source-only check failed: '+privacy.stdout)
report={'success':not errors,'areas':sorted(expected),'local_links_checked':checked,
 'historical_sources_verified':len(index['snapshots']),'historical_records':len(rows),
 'gallery_players':sum(x['include'] for x in catalog),'selected_lap_s':selectedV3['tiempo_s'],'selected_reference':'Final_V3_QR_2026_12_08','final_14_lap_s':47.530,'academic_status':'completed','historical_14_lap_s':selected['tiempo_s'],
 'errors':errors,'scope':'Packaging, source publication and recorded evidence; runtime verification is a separate recorded MATLAB check.'}
print(json.dumps(report,indent=2))
(ROOT/'PROJECT/Tools/project_checks.json').write_text(json.dumps(report,indent=2)+'\n',encoding='utf-8')
raise SystemExit(bool(errors))
