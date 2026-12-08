"""Verify final submission integrity and evidence without rerunning MATLAB."""
from pathlib import Path
import hashlib,json,zipfile,xml.etree.ElementTree as ET
ROOT=Path(__file__).resolve().parents[2]
delivery=ROOT/'PROJECT/Results/Final_Delivery'
result=ROOT/'PROJECT/Results/Complete Loop/Final_14_2026_12_08'
manifest=json.loads((delivery/'SHA256.json').read_text(encoding='utf-8'))
for name,digest in manifest['files'].items():
 assert hashlib.sha256((delivery/name).read_bytes()).hexdigest()==digest,name
assert (delivery/'Project_Report.pdf').read_bytes().startswith(b'%PDF-')
with zipfile.ZipFile(delivery/'Report_LaTeX_Sources.zip') as archive:
 assert not any(n.lower().endswith('.mlx') for n in archive.namelist())
 assert '\\label{sec:final14}' in archive.read('capitulos/08_resultados.tex').decode('utf-8')
with zipfile.ZipFile(delivery/'Project_Defence.pptx') as archive:
 ns={'p':'http://schemas.openxmlformats.org/presentationml/2006/main','a':'http://schemas.openxmlformats.org/drawingml/2006/main'}
 slides=[n for n in archive.namelist() if n.startswith('ppt/slides/slide') and n.endswith('.xml')]
 assert len(slides)==38
 counts=[len(ET.fromstring(archive.read(n)).findall('.//a:videoFile',ns)) for n in slides]
 assert max(counts)==1 and sum(counts)==10
 assert archive.read('ppt/media/video30.mp4')==(result/'Final_14_Complete_Loop_2D_x1.mp4').read_bytes()
 text=' '.join(ET.fromstring(archive.read('ppt/slides/slide27.xml')).itertext())
 assert 'Y: −10–15 m' in text
summary=json.loads((result/'Summary.json').read_text(encoding='utf-8'))
assert summary['finalizacion']=='Vuelta completada' and abs(summary['tiempo_s']-47.530)<1e-9
assert summary['porcentaje_CG_fuera_corredor']==0 and summary['sensores_estimador']
for name,digest in json.loads((result/'Source_Hashes.json').read_text(encoding='utf-8')).items():
 assert hashlib.sha256((ROOT/'PROJECT/Current State'/name).read_bytes()).hexdigest()==digest,name
catalog=json.loads((ROOT/'gallery/catalog.json').read_text(encoding='utf-8'))
assert catalog[-1]['id']=='final-validation-14' and catalog[-1]['include']
assert not any(item['group']=='temporary' for item in catalog)
print(json.dumps({'success':True,'submission_artifacts':len(manifest['files']),'presentation_slides':38,'embedded_videos':sum(counts),'max_videos_per_slide':max(counts),'runtime_files_match_final_run':11,'final_lap_s':summary['tiempo_s'],'scope':'Artifact integrity, frozen-source equality, recorded metrics and media structure; no new dynamics simulation.'},indent=2))
