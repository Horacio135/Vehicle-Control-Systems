from pathlib import Path
import json
import shutil
import re

base = Path(__file__).resolve().parent
repo = base.parent
dest = repo / "_site"
items = json.loads((base / "catalog.json").read_text(encoding="utf-8"))
assert len({item["path"] for item in items}) == len(items)
assert any(item["group"] == "current" and item["include"] for item in items)
html = (base / "index.html").read_text(encoding="utf-8")
start = html.index("const catalogue =") + len("const catalogue =")
embedded, _ = json.JSONDecoder().raw_decode(html[start:].lstrip())
assert embedded == items, "HTML/catalogue mismatch"
assert [item["development_order"] for item in items] == list(range(1, len(items)+1)), "Development chronology is not ordered"
for item in items:
    assert f'id="{item["container"]}"' in html, "Chronological container missing: " + item["id"]
for item in items:
    assert (repo / item["path"]).is_file(), item["path"]
assert dest.resolve().parent == repo.resolve() and dest.name == '_site'
if dest.exists():
    shutil.rmtree(dest)
dest.mkdir()
shutil.copy2(base / "index.html", dest / "index.html")
(dest / ".nojekyll").write_text("", encoding="utf-8")
for item in items:
    if item["include"]:
        for key in ("path", "poster"):
            source = repo / item[key]
            target = dest / item[key]
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(source, target)
print(f"Built gallery: {sum(item['include'] for item in items)} players; media and posters verified.")
